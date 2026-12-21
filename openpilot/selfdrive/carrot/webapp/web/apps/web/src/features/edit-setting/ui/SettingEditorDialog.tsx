import { For, Show, createEffect, createMemo, createSignal, createUniqueId } from 'solid-js';
import { Badge, Button, Dialog, IconReset, ProgressBar, TabPanel, TabPanels, Tabs, type TabItem } from '@carrot/ui';
import {
  catalogSignal,
  historySource,
  localeKey,
  requiresRestart,
  settingEditRestriction,
  formatSettingValue,
  itemDescriptionLines,
  linksToModelSettings,
  itemRangeLabel,
  itemTitle,
  popularValuesFor,
  setProfileSettingValue,
  setSettingValue,
  settingDefault,
  settingHistoryFor,
  settingValue,
  undoLatestSettingChange,
  type SettingChangeSource,
  type SettingItem,
  type SettingProfile,
  type SettingValue,
} from '@/entities/settings-catalog';
import { locale, t } from '@/shared/i18n';
import { SettingControl } from './SettingControl';
import './edit-setting.css';

const INITIAL_HISTORY_ROWS = 10;
const MORE_HISTORY_ROWS = 20;
const ITEM_HISTORY_LIMIT = 500;

type DetailTab = 'description' | 'popular' | 'history';

export interface SettingEditorDialogProps {
  open: boolean;
  item: SettingItem | null;
  profile: SettingProfile | null;
  onRelated: (name: string) => void;
  onClose: () => void;
  onSaved: (message: string) => void;
}

function formatTimestamp(epochSec: number, activeLocale: string): { iso: string; label: string } {
  const date = new Date(epochSec * 1000);
  const iso = Number.isFinite(date.getTime()) ? date.toISOString() : '';
  if (!iso) return { iso: '', label: '-' };
  try {
    const label = date.toLocaleString(activeLocale, {
      year: 'numeric',
      month: '2-digit',
      day: '2-digit',
      hour: '2-digit',
      minute: '2-digit',
      second: '2-digit',
      hour12: false,
    });
    return { iso, label };
  } catch {
    return { iso, label: iso };
  }
}


/**
 * Legacy Carrot Web-aligned setting detail sheet:
 * shows metadata + Description / Popular / History tabs without duplicating
 * the main inline control from the list.
 */
export function SettingEditorDialog(props: SettingEditorDialogProps) {
  const [activeTab, setActiveTab] = createSignal<DetailTab>('description');
  const [renderedItem, setRenderedItem] = createSignal<SettingItem | null>(props.item);
  const tabIdPrefix = createUniqueId();
  let content: HTMLDivElement | undefined;

  createEffect(
    () => props.item,
    (next) => {
      if (next) setRenderedItem(next);
    },
  );

  const [historyLimit, setHistoryLimit] = createSignal(INITIAL_HISTORY_ROWS);
  const restriction = createMemo(() => props.item ? settingEditRestriction(props.item.name, Boolean(props.profile)) : null);
  const readOnly = () => Boolean(restriction());
  const related = createMemo(() => (renderedItem()?.related ?? [])
    .map((name) => catalogSignal()?.itemByName[name])
    .filter((item): item is SettingItem => Boolean(item)));
  const guide = () => Object.values(renderedItem()?.guide?.[localeKey(locale())] ?? {});
  const history = createMemo(() => {
    const current = renderedItem();
    return current && !props.profile ? settingHistoryFor(current.name, ITEM_HISTORY_LIMIT) : [];
  });

  const popular = createMemo(() => {
    const current = renderedItem();
    return current ? popularValuesFor(current) : { updatedAt: '', topValues: [] };
  });

  const maxPopularCount = createMemo(() => {
    const counts = popular().topValues.map((entry) => entry.count);
    return Math.max(1, ...counts);
  });

  createEffect(
    () => props.item ? `${props.profile?.id ?? ''}:${props.item.name}` : null,
    (name, previous) => {
      if (!name) return;
      setActiveTab('description');
      setHistoryLimit(INITIAL_HISTORY_ROWS);
      // The native dialog stays mounted between related settings and after dismissal.
      const frame = requestAnimationFrame(() => {
        if (!content || !props.open) return;
        const guide = content.querySelector('details');
        if (guide) guide.open = false;
        if (previous) content.focus({ preventScroll: true });
        const body = content.closest('.cw-dialog__body');
        if (body) body.scrollTop = 0;
      });
      return () => cancelAnimationFrame(frame);
    },
  );

  const currentValue = (item: SettingItem): SettingValue =>
    (props.profile ? props.profile.values[item.name] : settingValue(item.name)) ?? settingDefault(item);

  const commit = (item: SettingItem, value: SettingValue, source: SettingChangeSource) => {
    if (!props.open || props.item?.name !== item.name) return false;
    return (props.profile
      ? setProfileSettingValue(props.profile.id, item.name, value)
      : setSettingValue(item.name, value, source)) !== null;
  };

  const tabs = createMemo<TabItem<DetailTab>[]>(() => [
    { value: 'description', label: t('settingsTabDescription') },
    { value: 'popular', label: t('settingsTabPopular') },
    ...(!props.profile ? [{ value: 'history' as const, label: t('settingsTabHistory'), count: history().length }] : []),
  ]);

  const riskTone = (item: SettingItem) => (item.risk === 'high' ? 'danger' : item.risk === 'medium' ? 'warning' : 'neutral');

  const handleResetDefault = () => {
    const current = props.item;
    if (!current || !commit(current, settingDefault(current), 'reset_defaults')) return;
    props.onSaved(t('settingsResetToast', { title: itemTitle(current, locale()) }));
  };

  const handleApplyPopular = (item: SettingItem, value: SettingValue) => {
    if (!commit(item, value, 'popular')) return;
    props.onSaved(
      t('settingsPopularAppliedToast', {
        title: itemTitle(item, locale()),
        value: formatSettingValue(item, value, locale()),
      }),
    );
  };

  const handleUndo = (item: SettingItem) => {
    if (!props.open || props.profile || props.item?.name !== item.name) return;
    const restored = undoLatestSettingChange(item.name);
    if (restored !== null) {
      props.onSaved(t('settingsHistoryUndoToast', { title: itemTitle(item, locale()) }));
    }
  };

  return (
    <Dialog
      backBehavior="route"
      open={props.open}
      title={renderedItem() ? itemTitle(renderedItem()!, locale()) : ''}
      closeLabel={t('close')}
      onClose={props.onClose}
      footer={
        <>
          <Button
            variant="ghost"
            size="sm"
            disabled={readOnly() || !renderedItem() || currentValue(renderedItem()!) === settingDefault(renderedItem()!)}
            onClick={handleResetDefault}
          >
            <IconReset class="cw-icon cw-icon--sm" />
            {t('settingsEditorDefault')}
          </Button>
          <span class="setting-dialog__spacer" />
          <Button variant="secondary" size="sm" onClick={() => props.onClose()}>
            {t('close')}
          </Button>
        </>
      }
    >
      <Show when={renderedItem()}>
        {(current) => {
          const descLines = createMemo(() => itemDescriptionLines(current(), locale()));
          const activeVal = () => currentValue(current());

          return (
            <div class="setting-dialog" ref={content} tabindex="-1" role="group" aria-label={itemTitle(current(), locale())}>
              <div class="setting-dialog__meta">
                <Show when={props.profile}>{(profile) => <strong>{profile().name}</strong>}</Show>
                <code class="setting-dialog__pid">{current().name}</code>
                <Show when={current().risk}>
                  <Badge tone={riskTone(current())}>
                    {current().risk === 'high' ? t('riskHigh') : t('riskMedium')}
                  </Badge>
                </Show>
              </div>

              <dl class="setting-dialog__kv">
                <div>
                  <dt>{t('settingsCurrentValue')}</dt>
                  <dd class="setting-dialog__kv-current">
                    {formatSettingValue(current(), activeVal(), locale())}
                  </dd>
                </div>
                <div>
                  <dt>{t('defaultLabel')}</dt>
                  <dd>{formatSettingValue(current(), settingDefault(current()), locale())}</dd>
                </div>
                <div>
                  <dt>{t('rangeLabel')}</dt>
                  <dd>{itemRangeLabel(current(), locale())}</dd>
                </div>
              </dl>

              <Show when={readOnly()}><p class="cw-supporting-text">{t(restriction() === 'profile' ? 'settingDepthProfileReadonly' : 'settingDepthReadonly')}</p></Show>
              <Show when={requiresRestart(current())}><p class="cw-supporting-text">{t('settingDepthRestartHint')}</p></Show>
              <Show when={current().detailParent || current().searchOnly}>
                <div class="setting-dialog__child-control">
                  <SettingControl
                    item={current()}
                    value={activeVal()}
                    disabled={readOnly()}
                    size="sm"
                    onChange={(value) => {
                      if (!commit(current(), value, 'web_ui')) return;
                      props.onSaved(
                        t('settingsDetailUpdatedToast', { title: itemTitle(current(), locale()) }),
                      );
                    }}
                  />
                </div>
              </Show>

              <Tabs
                items={tabs()}
                value={activeTab()}
                onChange={setActiveTab}
                ariaLabel={t('settingsDetailTabsLabel')}
                idPrefix={tabIdPrefix}
                size="sm"
              />

              <TabPanels
                activeKey={activeTab()}
                resetKey={`${props.open ? 'open' : 'closed'}:${current().name}`}
              >
                <TabPanel idPrefix={tabIdPrefix} value="description" active={activeTab() === 'description'}>
                  <Show when={descLines().length > 0}>
                    <div class="setting-dialog__desc">
                      <For each={descLines()}>
                        {(line) => <p class="setting-dialog__desc-line">{line}</p>}
                      </For>
                    </div>
                  </Show>
                  <Show when={guide().length > 0}>
                    <details class="setting-guide">
                      <summary class="cw-section-label">{t('settingDepthGuide')}</summary>
                      <For each={guide()}>{(text) => <p>{text}</p>}</For>
                    </details>
                  </Show>
                  <Show when={related().length > 0}>
                    <section class="setting-guide">
                      <h3 class="cw-section-label">{t('settingDepthRelated')}</h3>
                      <For each={related()}>{(item) => (
                        <button type="button" class="setting-guide__link" onClick={() => props.onRelated(item.name)}>
                          {itemTitle(item, locale())}
                        </button>
                      )}</For>
                    </section>
                  </Show>
                  <Show when={linksToModelSettings(current())}>
                    <a href="#/system/models?panel=onnx" class="setting-guide__link">{t('settingDepthOnnx')}</a>
                  </Show>
                </TabPanel>

                <TabPanel idPrefix={tabIdPrefix} value="popular" active={activeTab() === 'popular'}>
                  <div class="setting-context-block">
                    <div class="setting-context-block__head">
                      <span class="setting-context-block__name">{t('settingsPopularTitle')}</span>
                      <span class="setting-context-block__sub">{t('settingsPopularCommon')}</span>
                    </div>
                    <Show
                      when={popular().topValues.length > 0}
                      fallback={<p class="setting-context-empty">{t('settingsPopularEmpty')}</p>}
                    >
                      <span class="cw-supporting-text">{t('settingDepthPopular', {
                        count: popular().topValues.reduce((total, bucket) => total + bucket.count, 0),
                      })}</span>
                      <div class="setting-popular-rows">
                        <For each={popular().topValues}>
                          {(bucket) => {
                            const isCurrent = () => String(bucket.value) === String(activeVal());
                            const valueLabel = () => formatSettingValue(current(), bucket.value, locale());
                            const countLabel = () => t('settingsPopularSample', { count: bucket.count });
                            return (
                              <button
                                type="button"
                                class="setting-popular-row"
                                disabled={readOnly()}
                                data-active={isCurrent() ? 'true' : undefined}
                                onClick={() => handleApplyPopular(current(), bucket.value)}
                              >
                                <span class="setting-popular-row__main">
                                  <span class="setting-popular-row__top">
                                    <span class="setting-popular-row__value">{valueLabel()}</span>
                                    <Show when={isCurrent()}>
                                      <span class="setting-popular-row__active">
                                        {t('settingsPopularApplied')}
                                      </span>
                                    </Show>
                                  </span>
                                  <ProgressBar
                                    value={bucket.count}
                                    max={maxPopularCount()}
                                    ariaLabel={`${valueLabel()} · ${countLabel()}`}
                                  />
                                </span>
                                <span class="setting-popular-row__count">{countLabel()}</span>
                              </button>
                            );
                          }}
                        </For>
                      </div>
                      <Show when={popular().updatedAt}>
                        <p class="setting-context-block__foot">
                          {t('settingsPopularUpdated', { time: popular().updatedAt })}
                        </p>
                      </Show>
                    </Show>
                  </div>
                </TabPanel>

                <Show when={!props.profile}>
                <TabPanel idPrefix={tabIdPrefix} value="history" active={activeTab() === 'history'}>
                  <div class="setting-context-block">
                    <div class="setting-context-block__head">
                      <span class="setting-context-block__name">{t('settingsHistoryTitle')}</span>
                      <Show when={history().length > 0}>
                        <span class="setting-context-block__sub">
                          {t('settingsHistoryCount', { count: history().length })}
                        </span>
                      </Show>
                    </div>
                    <Show
                      when={history().length > 0}
                      fallback={<p class="setting-context-empty">{t('settingsHistoryEmpty')}</p>}
                    >
                      <ol class="setting-history-rows">
                        <For each={history().slice(0, historyLimit())}>
                          {(record, index) => {
                            const time = () => formatTimestamp(record.ts, locale());
                            return (
                              <li class="setting-history-row">
                                <div class="setting-history-row__main">
                                  <div class="setting-history-row__values">
                                    <span class="setting-history-row__prev">
                                      {formatSettingValue(current(), record.previous, locale())}
                                    </span>
                                    <span class="setting-history-row__arrow" aria-hidden="true">
                                      →
                                    </span>
                                    <span class="setting-history-row__next">
                                      {formatSettingValue(current(), record.next, locale())}
                                    </span>
                                  </div>
                                  <div class="setting-history-row__meta">
                                    <time class="setting-history-row__time" datetime={time().iso}>
                                      {time().label}
                                    </time>
                                    <Badge tone="neutral">{historySource(record.source)}</Badge>
                                  </div>
                                </div>
                                <Show when={index() === 0 && !readOnly()}>
                                  <Button
                                    variant="ghost"
                                    size="sm"
                                    onClick={() => handleUndo(current())}
                                  >
                                    {t('settingsHistoryUndo')}
                                  </Button>
                                </Show>
                              </li>
                            );
                          }}
                        </For>
                      </ol>
                      <Show when={history().length > historyLimit()}>
                        <Button variant="ghost" size="sm" onClick={() => setHistoryLimit(historyLimit() + MORE_HISTORY_ROWS)}>{t('settingDepthSeeMore')}</Button>
                      </Show>
                    </Show>
                  </div>
                </TabPanel>
                </Show>
              </TabPanels>
            </div>
          );
        }}
      </Show>
    </Dialog>
  );
}
