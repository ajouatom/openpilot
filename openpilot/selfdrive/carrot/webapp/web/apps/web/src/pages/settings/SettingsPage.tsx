import { For, Show, createEffect, createMemo, createSignal, onSettled } from 'solid-js';
import { useLocation, useNavigate, useParams } from '@solidjs/router';
import { Badge, Button, IconButton, IconChevronDown, IconInfo, IconSettings, IconStarFilled, SearchField, SegmentedControl, Skeleton, Toast } from '@carrot/ui';
import { SettingEditorDialog } from '@/features/edit-setting';
import { ProfilePreview, SettingsProfilesDialog } from '@/features/manage-profiles';
import { ConfirmActionDialog } from '@/features/confirm-action';
import {
  currentProfile,
  profileChangeCount,
  applyProfile,
  deleteProfile,
  overwriteProfile,
  catalogSignal,
  searchSettings,
  loadSettings,
  localizedText,
  profileDiffCount,
  reloadSettings,
  setProfileSettingValue,
  settingDefault,
  settingsFavorites,
  settingsProfiles,
  settingsStatus,
  settingsValues,
  visibleSectionItems,
  type SettingCategory,
  type SettingGroup,
  type SettingItem,
  type SettingProfile,
} from '@/entities/settings-catalog';
import { locale, t } from '@/shared/i18n';
import { createToast } from '@/shared/lib/toast';
import { GroupedSettingRows } from './ui/GroupedSettingRows';
import { SettingRow } from './ui/SettingRow';
import { SettingAuditDialog } from './ui/SettingAuditDialog';
import {
  type SettingsCollection,
  PROFILE_GROUP_PREFIX,
  SettingsCategoryNav,
} from './ui/SettingsCategoryNav';
import { LoadingRegion } from '@/shared/ui/loading';
import { DetailBack } from '@/shared/ui/detail-header';
import { SettingsMobileBar, SettingsMobileIndex } from './ui/SettingsMobileNav';
import './settings.css';

function stableItems(previous: SettingItem[] | undefined, next: SettingItem[]) {
  return previous && previous.length === next.length && next.every((item, i) => item === previous[i])
    ? previous : next;
}

function SettingsLoading() {
  return (
    <LoadingRegion title={t('settingsTitle')} label={t('settingsLoading')}>
      <div class="settings-layout" aria-hidden="true">
        <div class="settings-cat-scroll">
          <div class="settings-cat-nav">
            {Array.from({ length: 6 }, () => <Skeleton shape="text" />)}
          </div>
        </div>
        <div class="settings-skeleton">
          {Array.from({ length: 6 }, () => <Skeleton class="settings-skeleton__row" shape="text" />)}
        </div>
      </div>
    </LoadingRegion>
  );
}

export function SettingsPage() {
  const params = useParams();
  const location = useLocation<{ fromSettingsIndex?: boolean; fromSettingsRow?: boolean }>();
  const fromRow = () => location.state?.fromSettingsRow ?? window.history.state?.fromSettingsRow;
  const navigate = useNavigate();

  const { message: toastMessage, show: showToast, clear: clearToast } = createToast();
  const [profilesOpen, setProfilesOpen] = createSignal(false);
  const [auditOpen, setAuditOpen] = createSignal(false);
  createEffect(
    () => location.query.panel === 'fingerprint' && settingsStatus() === 'ready',
    (open) => {
      if (!open) return;
      setAuditOpen(true);
      navigate('/settings', { replace: true, scroll: false });
    },
  );
  type ProfileTask = { profile: SettingProfile; action: 'overwrite' | 'delete'; restoreFocus: () => void };
  const [preview, setPreview] = createSignal<SettingProfile | null>(null);
  const [pending, setPending] = createSignal<ProfileTask | null>(null);
  const apply = (profile: SettingProfile) => {
    const count = applyProfile(profile.id);
    showToast(count
      ? t('settingsProfilesAppliedToast', { name: profile.name, count })
      : t('settingsProfilesUnchangedToast', { name: profile.name }));
  };
  const requestApply = (profile: SettingProfile) => {
    if (profileChangeCount(profile)) setPreview(profile);
    else apply(profile);
  };
  const confirmation = createMemo(() => {
    const task = pending();
    if (!task) return null;
    const { action, profile } = task;
    const remove = action === 'delete';
    const label = t(remove ? 'settingsProfilesDelete' : 'settingsProfilesOverwrite');
    return {
      title: label,
      body: t(remove ? 'settingsProfilesDeleteConfirm' : 'settingsProfilesOverwriteConfirm', { name: profile.name }),
      confirm: label,
    };
  });
  const confirmProfileAction = () => {
    const task = pending();
    setPending(null);
    if (!task) return;
    const { action, profile } = task;
    const remove = action === 'delete';
    const result = remove ? deleteProfile(profile.id) : overwriteProfile(profile.id);
    task.restoreFocus();
    if (result) showToast(t(remove ? 'settingsProfilesDeletedToast' : 'settingsProfilesSavedToast', { name: result.name }));
  };
  createEffect(
    () => location.query.profiles === '1' && settingsStatus() === 'ready',
    (open) => {
      if (!open) return;
      setProfilesOpen(true);
      navigate('/settings', { replace: true, scroll: false });
    },
  );
  const [profileQuery, setProfileQuery] = createSignal('');
  const [profileFilter, setProfileFilter] = createSignal<'changed' | 'all'>('all');
  const [lastDetailGroup, setLastDetailGroup] = createSignal<SettingGroup | null>(null);
  const [lastCollection, setLastCollection] = createSignal<SettingsCollection | null>(null);
  const [lastDetailProfileId, setLastDetailProfileId] = createSignal<string | null>(null);
  let detailPaneRef: HTMLDivElement | undefined;
  let primaryPaneRef: HTMLDivElement | undefined;
  let sidebarRef: HTMLDivElement | undefined;
  const compactQuery = window.matchMedia('(max-width: 819px)');
  const [compact, setCompact] = createSignal(compactQuery.matches);
  let prevRenderedKey = '';

  onSettled(() => {
    void loadSettings();
    const resize = () => setCompact(compactQuery.matches);
    compactQuery.addEventListener('change', resize);
    return () => compactQuery.removeEventListener('change', resize);
  });

  const categoryParam = () => {
    const value = (params as Record<string, unknown>).category;
    return typeof value === 'string' ? value : '';
  };

  const activeCategory = createMemo<SettingCategory | null>(() => {
    const catalog = catalogSignal();
    if (!catalog) return null;
    const requested = categoryParam();
    if (requested && catalog.categoryById[requested]) return catalog.categoryById[requested];
    return catalog.categories[0] ?? null;
  });

  const requestedGroupId = (): string => {
    const value = location.query.group;
    if (Array.isArray(value)) return value[0] ?? '';
    return typeof value === 'string' ? value : '';
  };

  // Compare live values, not history or the active profile snapshot. Keep the
  // same rows mounted while stepping a value that is already non-default.
  const modifiedItems = createMemo<SettingItem[]>((previous) => {
    const values = settingsValues();
    const changed = catalogSignal()?.items.filter((item) =>
      values[item.name] !== undefined && values[item.name] !== settingDefault(item),
    ) ?? [];
    return stableItems(previous, changed);
  });
  const modified: SettingsCollection = {
    id: '__modified',
    title: () => t('settingsModifiedTitle'),
    count: () => modifiedItems().length,
    icon: IconSettings,
  };
  const collections: SettingsCollection[] = [
    { id: '__favorites', title: () => t('settingsFavoritesTitle'), count: () => settingsFavorites().length, icon: IconStarFilled },
  ];
  // Retain search results and old links without a permanent entry in either index.
  const collection = () => requestedGroupId() === modified.id
    ? modified
    : collections.find((entry) => entry.id === requestedGroupId()) ?? null;

  const activeProfileView = createMemo<SettingProfile | null>(() => {
    const id = requestedGroupId();
    if (!id.startsWith(PROFILE_GROUP_PREFIX)) return null;
    const pid = id.slice(PROFILE_GROUP_PREFIX.length);
    return settingsProfiles().find((p) => p.id === pid) ?? null;
  });

  const activeGroup = createMemo<SettingGroup | null>(() => {
    const id = requestedGroupId();
    const category = activeCategory();
    if (!id || collection() || id.startsWith(PROFILE_GROUP_PREFIX) || !category) {
      return null;
    }
    return category.groups.find((group) => group.id === id) ?? null;
  });

  const isDrillOpen = () => Boolean(activeGroup() || collection() || activeProfileView());

  // Keep the last opened mobile detail content intact while the detail pane
  // glides off-screen during Pop so rows/title never swap mid-slide.
  createEffect(
    () => ({ group: activeGroup(), selected: collection(), prof: activeProfileView() }),
    ({ group, selected, prof }) => {
      if (!group && !selected && !prof) return;
      setLastCollection(selected);
      setLastDetailProfileId(prof?.id ?? null);
      setLastDetailGroup(group);
    },
  );

  // Desktop always displays one selected group (defaults to first group of
  // activeCategory when URL has no `?group=`), matching the left sidebar.
  const desktopGroup = createMemo<SettingGroup | null>(() => {
    if (collection() || activeProfileView()) return null;
    const explicit = activeGroup();
    if (explicit) return explicit;
    return activeCategory()?.groups[0] ?? null;
  });

  const renderedCollection = () => !isDrillOpen() && compact() ? lastCollection() : collection();
  const isModified = () => renderedCollection() === modified;

  const renderedProfile = createMemo<SettingProfile | null>(() => {
    if (isDrillOpen()) return activeProfileView();
    if (compact()) {
      const pid = lastDetailProfileId();
      return pid ? (settingsProfiles().find((p) => p.id === pid) ?? null) : null;
    }
    return null;
  });

  const renderedGroup = createMemo<SettingGroup | null>(() => {
    if (renderedCollection() || renderedProfile()) return null;
    if (isDrillOpen()) return activeGroup() ?? desktopGroup();
    if (compact()) {
      return lastDetailGroup() ?? desktopGroup();
    }
    return desktopGroup();
  });

  // Search depends on the query and locale, never on a profile value edit.
  const profileMatches = createMemo(() => {
    const cat = catalogSignal();
    const q = profileQuery().trim();
    return cat && q ? new Set(searchSettings(cat, q, locale()).map(({ item }) => item.name)) : null;
  });

  const profileVisibleItems = createMemo<SettingItem[]>((previous) => {
    const cat = catalogSignal();
    const onlyChanged = profileFilter() === 'changed';
    const prof = onlyChanged ? renderedProfile() : null;
    if (!cat || (onlyChanged && !prof)) return [];
    const matches = profileMatches();
    const visible = cat.items.filter((item) => {
      if (item.detailParent || item.searchOnly || (matches && !matches.has(item.name))) return false;
      if (!prof) return true;
      const fallback = settingDefault(item);
      return (prof.values[item.name] ?? fallback) !== fallback;
    });
    return stableItems(previous, visible);
  });

  const favoriteItems = createMemo<SettingItem[]>(() => {
    const cat = catalogSignal();
    if (!cat) return [];
    return settingsFavorites()
      .map((name) => cat.itemByName[name])
      .filter((item): item is SettingItem => Boolean(item));
  });

  createEffect(
    () => {
      const catalog = catalogSignal();
      const requested = categoryParam();
      return catalog && requested && !catalog.categoryById[requested] ? requested : null;
    },
    (invalid) => {
      if (invalid) navigate('/settings', { replace: true });
    },
  );

  const requestedItemName = (): string => {
    const value = location.query.item;
    if (Array.isArray(value)) return value[0] ?? '';
    return typeof value === 'string' ? value : '';
  };

  const requestedItem = createMemo<SettingItem | null>(() => {
    const name = requestedItemName();
    const catalog = catalogSignal();
    if (!name || !catalog) return null;
    if (requestedGroupId().startsWith(PROFILE_GROUP_PREFIX) && !activeProfileView()) return null;
    return catalog.itemByName[name] ?? null;
  });

  const openEditor = (name: string) => {
    const category = activeCategory();
    if (!category) return;
    const group = requestedGroupId();
    const q = new URLSearchParams();
    if (group) q.set('group', group);
    q.set('item', name);
    // A related setting replaces the current sheet without adding another Back step.
    const replace = Boolean(requestedItem());
    navigate(`/settings/${category.id}?${q.toString()}`, {
      replace, scroll: false, state: { fromSettingsRow: !replace || Boolean(fromRow()) },
    });
  };

  const closeEditor = () => {
    if (fromRow()) {
      navigate(-1);
      return;
    }
    const category = activeCategory();
    const group = requestedGroupId();
    if (!category) {
      navigate('/settings', { replace: true, scroll: false });
      return;
    }
    const suffix = group ? `?group=${encodeURIComponent(group)}` : '';
    navigate(`/settings/${category.id}${suffix}`, { replace: true, scroll: false });
  };

  const selectMobileGroup = (categoryId: string, groupId: string) => {
    if (detailPaneRef) detailPaneRef.scrollTop = 0;
    navigate(`/settings/${categoryId}?group=${encodeURIComponent(groupId)}`, {
      scroll: false, state: { fromSettingsIndex: compact() && !isDrillOpen() },
    });
  };

  const selectCollection = (id: string) => {
    const category = activeCategory();
    if (category) selectMobileGroup(category.id, id);
  };

  const selectProfile = (profileId: string) => {
    if (detailPaneRef) detailPaneRef.scrollTop = 0;
    setProfileQuery('');
    setProfileFilter('all');
    const category = activeCategory();
    if (!category) return;
    navigate(
      `/settings/${category.id}?group=${encodeURIComponent(`${PROFILE_GROUP_PREFIX}${profileId}`)}`,
      { scroll: false },
    );
  };

  const exitMobileGroup = () => {
    const category = activeCategory();
    if (activeProfileView()) setProfilesOpen(true);
    if (location.state?.fromSettingsIndex ?? window.history.state?.fromSettingsIndex) navigate(-1);
    else navigate(category ? `/settings/${category.id}` : '/settings', { replace: true, scroll: false });
  };

  // Desktop scroll continuity: jump to top when switching sidebar groups,
  // without resetting scroll when opening/closing the detail dialog.
  const activeViewKey = createMemo(() => {
    const selected = collection();
    if (selected) return selected.id;
    const prof = activeProfileView();
    if (prof) return `${PROFILE_GROUP_PREFIX}${prof.id}`;
    return desktopGroup()?.id ?? '';
  });

  // Only scroll the pane that owns the selection. The list stays mounted
  // during the slide, so an already visible row keeps its exact position.
  const reveal = (pane: HTMLElement, row: HTMLElement) => {
    const bounds = pane.getBoundingClientRect();
    const target = row.getBoundingClientRect();
    const bottom = Math.min(bounds.bottom, window.innerHeight);
    if (target.top < bounds.top) pane.scrollTop += target.top - bounds.top;
    else if (target.bottom > bottom) pane.scrollTop += target.bottom - bottom;
  };
  let mobileGroup = '';
  createEffect(
    () => ({ mobile: compact(), key: activeViewKey(), open: isDrillOpen(), lang: locale() }),
    ({ mobile, key: nextKey, open }) => {
      const hadView = Boolean(prevRenderedKey);
      if (!mobile && prevRenderedKey && nextKey && nextKey !== prevRenderedKey) {
        window.scrollTo({ top: 0, behavior: 'instant' });
      }
      prevRenderedKey = nextKey;
      const previous = mobileGroup;
      mobileGroup = mobile && open ? nextKey : '';
      const frame = requestAnimationFrame(() => {
        if (!mobile) {
          const selected = sidebarRef?.querySelector<HTMLElement>('[aria-current="page"]');
          if (selected && sidebarRef) reveal(sidebarRef, selected);
        } else if (hadView && open && previous !== nextKey && !requestedItem()) {
          detailPaneRef?.querySelector<HTMLElement>('.settings-drill-bar__back')?.focus({ preventScroll: true });
        } else if (!open && previous && primaryPaneRef) {
          // Modified settings can be opened from search but has no matching index row.
          const selector = previous === modified.id ? '.settings-drill-row' : `[data-group="${CSS.escape(previous)}"]`;
          const row = primaryPaneRef.querySelector<HTMLElement>(selector);
          if (row) {
            reveal(primaryPaneRef, row);
            row.focus({ preventScroll: true });
          }
        }
      });
      return () => cancelAnimationFrame(frame);
    },
  );

  const profileLabel = createMemo(() =>
    [t('settingsProfilesButton'), currentProfile().name,
      ...(profileChangeCount(currentProfile()) ? [t('settingsProfilesUnsaved')] : [])].join(' · '),
  );

  return (
    <div
      class="cw-page settings-page cw-drill-host"
      data-drill-open={isDrillOpen() ? 'true' : undefined}
    >
      <Show when={settingsStatus() === 'error'}>
        <section class="settings-error" role="alert">
          <h1 class="cw-page-head__title settings-title">{t('settingsLoadError')}</h1>
          <p class="settings-error__hint">{t('settingsLoadErrorHint')}</p>
          <Button variant="primary" onClick={() => void reloadSettings()}>
            {t('retry')}
          </Button>
        </section>
      </Show>

      <Show when={settingsStatus() !== 'error'}>
        <Show when={catalogSignal()} fallback={<SettingsLoading />}>
          {(catalog) => (
            <>
              <div ref={primaryPaneRef} inert={compact() && isDrillOpen()} class="cw-drill-pane cw-drill-pane--primary settings-pane--primary">
                <header class="cw-page-head settings-head">
                  <div class="settings-head__main">
                    <div class="cw-page-head__main">
                      <h1 class="cw-page-head__title settings-title">{t('settingsTitle')}</h1>
                      <span class="cw-page-head__meta settings-head__count">
                        {t('settingsCategoryCount', { count: catalog().visibleItemCount })}
                      </span>
                    </div>
                    <IconButton
                      class="settings-audit-trigger"
                      size="sm"
                      label={t('settingDepthCode')}
                      aria-haspopup="dialog"
                      onClick={() => setAuditOpen(true)}
                    >
                      <IconInfo />
                    </IconButton>
                  </div>
                  <Button
                    variant="secondary"
                    size="sm"
                    class="cw-page-head__control settings-profiles-trigger"
                    aria-haspopup="dialog"
                    aria-expanded={profilesOpen()}
                    aria-label={profileLabel()}
                    title={profileLabel()}
                    onClick={() => setProfilesOpen(true)}
                  >
                    <span class="settings-profiles-trigger__label">
                      {profileLabel()}
                    </span>
                    <IconChevronDown class="cw-icon--sm" />
                  </Button>
                </header>

                <SettingsMobileIndex
                  onSelectGroup={selectMobileGroup}
                  collections={collections}
                  onSelectCollection={selectCollection}
                />
              </div>

              <div
                ref={detailPaneRef}
                inert={compact() && !isDrillOpen()}
                class="cw-drill-pane cw-drill-pane--detail settings-pane--detail"
              >
                <Show when={compact() && !renderedProfile()}>
                  <SettingsMobileBar
                    activeGroup={renderedGroup()}
                    collection={renderedCollection()}
                    onBack={exitMobileGroup}
                  />
                </Show>

                <div class="settings-layout">
                  <div ref={sidebarRef} class="settings-cat-scroll">
                    <SettingsCategoryNav
                      activeCategoryId={activeCategory()?.id ?? ''}
                      activeGroupId={activeViewKey()}
                      onSelectGroup={selectMobileGroup}
                      collections={collections}
                      onSelectCollection={selectCollection}
                    />
                  </div>
                  <div class="settings-content">
                    <Show when={renderedProfile()}>
                      {(prof) => {
                        let action!: HTMLDivElement;
                        const diffCount = createMemo(() => profileDiffCount(prof()));
                        const isApplied = () => currentProfile().id === prof().id && !profileChangeCount(prof());
                        return (
                          <div class="settings-profile-view">
                            <header class={compact() ? 'settings-profile-view__head detail-header' : 'settings-profile-view__head'}>
                              <Show when={compact()} fallback={<h2 class="cw-section-title settings-category-title">{prof().name}</h2>}>
                                <h1 class="cw-section-title settings-category-title detail-heading" aria-label={prof().name}>
                                  <DetailBack
                                    title={prof().name}
                                    backClass="settings-drill-bar__back"
                                    backLabel={t('settingsProfilesReturn')}
                                    back={exitMobileGroup}
                                  />
                                </h1>
                              </Show>
                              <div class="settings-profile-view__action" ref={action} tabindex="-1">
                                <Show when={isApplied()} fallback={
                                  <Button
                                    variant="primary"
                                    size="sm"
                                    aria-label={t('settingsProfilesApplyNow')}
                                    onClick={() => {
                                      // Applying replaces the button. Keep the focus target in the header.
                                      action.focus({ preventScroll: true });
                                      requestApply(prof());
                                    }}
                                  >
                                    {t('settingsProfilesApply')}
                                  </Button>
                                }>
                                  <Badge tone="accent">{t('settingsProfilesActive')}</Badge>
                                </Show>
                              </div>
                            </header>
                            <p class="cw-supporting-text settings-profile-view__hint">
                              {t('settingsProfilesEditingHint')}
                            </p>
                            <div class="settings-profile-view__toolbar">
                              <SearchField
                                value={profileQuery()}
                                onInput={setProfileQuery}
                                placeholder={t('settingsProfilesSearchPlaceholder')}
                                ariaLabel={t('settingsProfilesSearchPlaceholder')}
                                clearLabel={t('clear')}
                              />
                              <SegmentedControl
                                ariaLabel={t('settingsProfilesTitle')}
                                value={profileFilter()}
                                options={[
                                  {
                                    value: 'all',
                                    label: `${t('settingsProfilesFilterAll')} (${catalog().visibleItemCount})`,
                                  },
                                  {
                                    value: 'changed',
                                    label: `${t('settingsProfilesFilterChanged')} (${diffCount()})`,
                                  },
                                ]}
                                onChange={(next) => setProfileFilter(next === 'changed' ? 'changed' : 'all')}
                              />
                            </div>
                            <GroupedSettingRows
                              catalog={catalog()}
                              items={profileVisibleItems()}
                              empty={profileQuery().trim() ? t('paletteNoResults') : t('settingsProfilesEmptyChanged')}
                              row={(item) => (
                                <SettingRow
                                  item={item}
                                  valueOverride={prof().values[item.name] ?? settingDefault(item)}
                                  onValueChange={(next) => setProfileSettingValue(prof().id, item.name, next)}
                                  onOpen={openEditor}
                                />
                              )}
                            />
                          </div>
                        );
                      }}
                    </Show>
                    <Show when={renderedCollection() && !renderedProfile()}>
                      <div class="settings-content__head">
                        <h2 class="cw-section-title settings-category-title">{renderedCollection()?.title()}</h2>
                        <span class="cw-supporting-text settings-category-count">
                          {t('settingsCategoryCount', { count: renderedCollection()?.count() ?? 0 })}
                        </span>
                      </div>
                      <GroupedSettingRows
                        catalog={catalog()}
                        items={isModified() ? modifiedItems() : favoriteItems()}
                        empty={isModified() ? t('settingsModifiedEmpty') : t('settingsFavoritesEmpty')}
                        row={(item) => <SettingRow item={item} onOpen={openEditor} showDefault={isModified()} />}
                      />
                    </Show>
                    <Show when={!renderedCollection() && !renderedProfile()}>
                      <Show
                        when={renderedGroup()}
                        fallback={<p class="settings-empty">{t('settingsEmptyCategory')}</p>}
                      >
                        {(group) => {
                          const sections = createMemo(() =>
                            group()
                              .sections.map((section) => ({
                                section,
                                items: visibleSectionItems(section, catalog()),
                              }))
                              .filter((entry) => entry.items.length > 0));
                          return (
                            <>
                              <div class="settings-content__head">
                                <h2 id={`group-${group().id}`} class="cw-section-title settings-category-title">
                                  {localizedText(group().labels, locale(), group().id)}
                                </h2>
                                <span class="cw-supporting-text settings-category-count">
                                  {t('settingsCategoryCount', { count: group().count })}
                                </span>
                              </div>
                              <Show when={sections().length > 0}>
                                <section class="settings-group" aria-labelledby={`group-${group().id}`}>
                                  <For each={sections()}>
                                    {(entry) => (
                                      <div class="settings-section">
                                        <Show when={entry.section.labels}>
                                          <h3 class="cw-section-label settings-section__title">
                                            {localizedText(entry.section.labels, locale(), '')}
                                          </h3>
                                        </Show>
                                        <div class="settings-list">
                                          <For each={entry.items}>
                                            {(item) => <SettingRow item={item} onOpen={openEditor} />}
                                          </For>
                                        </div>
                                      </div>
                                    )}
                                  </For>
                                </section>
                              </Show>
                            </>
                          );
                        }}
                      </Show>
                    </Show>
                  </div>
                </div>
              </div>
            </>
          )}
        </Show>
      </Show>

      <SettingAuditDialog open={auditOpen()} onClose={() => setAuditOpen(false)} onItem={(name) => {
        setAuditOpen(false);
        const hit = catalogSignal()?.searchIndex.find((entry) => entry.item.name === name);
        if (hit) navigate('/settings/' + hit.category.id + '?' + new URLSearchParams({ group: hit.group.id, item: name }));
      }} />
      <SettingEditorDialog
        open={Boolean(requestedItem())}
        item={requestedItem()}
        profile={activeProfileView()}
        onRelated={openEditor}
        onClose={closeEditor}
        onSaved={showToast}
      />
      <SettingsProfilesDialog
        open={profilesOpen()}
        onClose={() => {
          clearToast();
          setProfilesOpen(false);
        }}
        feedback={toastMessage()}
        onToast={showToast}
        onEditProfile={selectProfile}
        onApply={requestApply}
        onManage={(profile, action, restoreFocus) => setPending({ profile, action, restoreFocus })}
      />
      <ProfilePreview profile={preview()} onClose={() => setPreview(null)} onResult={showToast} />
      <ConfirmActionDialog
        open={Boolean(confirmation())}
        title={confirmation()?.title ?? ''}
        body={confirmation()?.body ?? ''}
        confirmLabel={confirmation()?.confirm ?? ''}
        cancelLabel={t('cancel')}
        onClose={() => setPending(null)}
        onConfirm={confirmProfileAction}
      />
      <Show when={!profilesOpen()}><Toast message={toastMessage()} /></Show>
    </div>
  );
}
