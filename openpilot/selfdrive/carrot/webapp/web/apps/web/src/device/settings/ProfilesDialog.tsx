import { createEffect, createMemo, createSignal, createUniqueId, For, Show } from 'solid-js';
import type { ProfileInfo, SettingsSnapshot } from '@carrot/protocol';
import { ActionMenu, type ActionMenuItem, Badge, Button, Dialog, Spinner } from '@carrot/ui';
import type { Locale } from '@/shared/lib/shell-copy';
import { LoadingDelay } from '@/shared/ui/loading';
import { copy } from './labels';
import { ProfileGit } from './ProfileGit';
import { builtin, profileLabels, profileName } from './profileLabels';
import type { ProfileTools } from './profiles';
import './profiles.css';

type Panel = { action: 'list' | 'create'; profile?: undefined } | { action: 'rename'; profile: ProfileInfo };
type Task = { action: 'overwrite' | 'delete'; profile: ProfileInfo };

const cleanName = (name: string) => name.trim().replace(/\s+/g, ' ');

function savedTime(value: string, locale: Locale) {
  const date = new Date(value);
  return Number.isFinite(date.getTime()) ? date.toLocaleString(locale, {
    month: '2-digit', day: '2-digit', hour: '2-digit', minute: '2-digit', hour12: false,
  }) : '';
}

export function ProfilesDialog(props: {
  open: boolean; tools: ProfileTools; locale: Locale; snapshot: SettingsSnapshot; feedback: string;
  onToast: (message: string) => void; onApply: (profile: ProfileInfo) => void; onEdit: (id: string) => void; onClose: () => void;
}) {
  const t = () => profileLabels[props.locale];
  const common = () => copy[props.locale];
  const [panel, setPanel] = createSignal<Panel>({ action: 'list' });
  const [task, setTask] = createSignal<Task>();
  const [name, setName] = createSignal('');
  const duplicateId = createUniqueId();
  let sheet!: HTMLDivElement;
  const index = () => props.tools.index();
  const listed = () => !!index();
  const profiles = createMemo(() => [...(index()?.profiles ?? [])]
    .sort((a, b) => Number(b.id === builtin) - Number(a.id === builtin)));
  const full = () => profiles().length - 1 >= (index()?.limit ?? 0);
  const label = (row: ProfileInfo) => profileName(row, props.locale);
  const blocked = () => !index()?.can_manage || (!!props.tools.error() && props.tools.error() !== 'invalid');
  const duplicate = () => profiles().some(row => row.id !== panel().profile?.id
    && cleanName(label(row)).toLowerCase() === cleanName(name()).toLowerCase());
  const title = () => {
    const { action } = panel();
    return action === 'list' ? t().title : t()[action];
  };
  createEffect(() => props.open && listed(), ready => {
    if (!ready) return;
    // The list arrives after the window opens. Start where it would have started.
    const frame = requestAnimationFrame(() => {
      const dialog = sheet.closest('dialog');
      if (document.activeElement?.closest('.cw-dialog__head') && dialog?.contains(document.activeElement))
        (sheet.querySelector<HTMLElement>('button:enabled') ?? dialog.querySelector<HTMLElement>('.profile-add:enabled'))
          ?.focus({ preventScroll: true });
    });
    return () => cancelAnimationFrame(frame);
  });

  createEffect(() => props.open && props.feedback, message => {
    if (!message) return;
    // Applying takes the menu away from the default row.
    const frame = requestAnimationFrame(() => {
      if (document.activeElement === document.body)
        sheet.querySelector<HTMLElement>('[data-active="true"] .profile-row__name')?.focus({ preventScroll: true });
    });
    return () => cancelAnimationFrame(frame);
  });

  // A row can be replaced or lose its menu. Never leave the keyboard outside the window.
  function focusRow(id?: string) {
    requestAnimationFrame(() => {
      const row = Array.from(sheet.querySelectorAll<HTMLElement>('[data-profile]')).find(el => el.dataset.profile === id);
      const target = row?.querySelector<HTMLElement>('button:enabled')
        ?? sheet.closest('dialog')?.querySelector<HTMLElement>('.profile-add:enabled, button:enabled');
      target?.focus({ preventScroll: true });
    });
  }

  function backToList(id = panel().profile?.id) {
    if (props.tools.error() === 'invalid') props.tools.clear();
    setPanel({ action: 'list' });
    focusRow(id);
  }

  function open(page: Panel) {
    if (blocked()) return;
    setName(page.action === 'rename' ? page.profile.name : '');
    setPanel(page);
    requestAnimationFrame(() => {
      const field = sheet.querySelector<HTMLInputElement>('input[name="profile"]');
      field?.focus();
      field?.select();
    });
  }

  const applied = (row: ProfileInfo) => row.active && row.matches;
  function actions(profile: ProfileInfo): ActionMenuItem[] {
    const items: ActionMenuItem[] = [];
    if (!applied(profile)) items.push({ label: t().apply, onSelect: () => {
      // The default row loses its only action after applying.
      if (profile.id === builtin) sheet.querySelector<HTMLElement>('.profile-row__name')?.focus({ preventScroll: true });
      props.onApply(profile);
    } });
    if (profile.id !== builtin) items.push(
      { label: t().edit, onSelect: () => props.onEdit(profile.id) },
      { label: t().rename, onSelect: () => open({ action: 'rename', profile }) },
      { label: t().overwrite, onSelect: () => setTask({ action: 'overwrite', profile }) },
      { label: t().delete, tone: 'danger', separatorBefore: true, onSelect: () => setTask({ action: 'delete', profile }) },
    );
    return items;
  }

  async function refresh() {
    const page = panel();
    const data = await props.tools.refresh();
    // Keep an unsaved name only while the same target is still available.
    if (!data || data.can_manage && (page.action === 'create' && data.profiles.length - 1 < data.limit
      || page.action === 'rename' && data.profiles.some(row => row.id === page.profile.id && row.name === page.profile.name))) return;
    backToList();
  }

  const disabled = () => props.tools.busy() || blocked() || !cleanName(name()) || duplicate() || (panel().action === 'create' && full());
  async function submit(event: SubmitEvent) {
    event.preventDefault();
    const page = panel();
    if (disabled() || page.action === 'list') return;
    const next = cleanName(name());
    const known = new Set(profiles().map(row => row.id));
    if (!await props.tools.mutate({ action: page.action, id: page.profile?.id, name: next })) return;
    props.onToast((page.action === 'rename' ? t().renamed : t().saved).replace('{name}', () => next));
    backToList(page.profile?.id ?? profiles().find(row => !known.has(row.id))?.id);
  }

  async function confirm() {
    const current = task();
    if (!current || blocked()) return;
    setTask(undefined);
    const { action, profile } = current;
    const done = await props.tools.mutate({ action, id: profile.id });
    if (done) props.onToast((action === 'delete' ? t().deleted : t().saved).replace('{name}', () => profile.name));
    focusRow(profile.id);
  }

  return (
    <>
      <Dialog open={props.open} title={title()} closeLabel={panel().action === 'list' ? common().close : common().cancel}
        class="profiles-dialog" onClose={() => panel().action === 'list' ? props.onClose() : backToList()}
        headerActions={
          <Show when={panel().action === 'list'}>
            <Button class="profile-add" size="sm" variant="ghost" disabled={blocked() || full()}
              onClick={() => open({ action: 'create' })}>{t().add}</Button>
          </Show>
        }
      >
        <div class="profile-sheet" ref={sheet}>
          <Show when={props.tools.error()}>{error =>
            <div class="app-prefs-group__actions">
              <p role="alert">{t()[error()]}</p>
              <Button size="sm" disabled={props.tools.busy()} onClick={() => void refresh()}>{common().refresh}</Button>
            </div>
          }</Show>
          <Show when={panel().action === 'list'} fallback={
            <form class="profile-form" data-action={panel().action} onSubmit={submit}>
              <input name="profile" class="profile-form__input" type="text" autocomplete="off"
                aria-label={panel().action === 'rename' ? t().rename : t().name}
                value={name()} maxlength={index()?.name_limit} placeholder={t().placeholder}
                aria-invalid={duplicate() ? 'true' : undefined} aria-describedby={duplicate() ? duplicateId : undefined}
                onInput={event => setName(event.currentTarget.value)} />
              <Show when={duplicate()}><p id={duplicateId} role="alert">{t().duplicate}</p></Show>
              <div class="profile-form__actions">
                <Button size="sm" variant="ghost" onClick={() => backToList()}>{common().cancel}</Button>
                <Button size="sm" type="submit" variant="primary" disabled={disabled()}>{common().save}</Button>
              </div>
            </form>
          }>
            <Show when={index()} fallback={
              <Show when={!props.tools.error()}>
                <LoadingDelay><p role="status"><Spinner size="sm" /> {common().loading}</p></LoadingDelay>
              </Show>
            }>{data => <>
              <Show when={!data().can_manage}><p class="cw-supporting-text">{common().readOnly}</p></Show>
              <Show when={data().can_manage && full()}><p class="cw-supporting-text">{t().limit}</p></Show>
              <ul class="profile-list">
                <For each={profiles()}>{row => {
                  const menu = () => t().actions.replace('{name}', () => label(row));
                  return (
                    <li class="profile-row" data-profile={row.id} data-active={row.active ? 'true' : 'false'}>
                      <div class="profile-row__head">
                        <div class="profile-row__identity">
                          <strong class="profile-row__name" title={label(row)} tabindex="-1">{label(row)}</strong>
                          <Show when={applied(row)}><Badge tone="accent">{t().active}</Badge></Show>
                        </div>
                        <span class="profile-row__meta">
                          {row.active && !row.matches ? t().changed
                            : row.id === builtin ? t().defaultHint : savedTime(row.updated_at, props.locale)}
                        </span>
                        <Show when={row.id !== builtin && row.git}>{git =>
                          <ProfileGit git={git()} locale={props.locale} />
                        }</Show>
                      </div>
                      <Show when={data().can_manage && (row.id !== builtin || !applied(row))}>
                        <ActionMenu class="profile-actions" label={menu()} menuLabel={menu()} items={blocked() ? [] : actions(row)} />
                      </Show>
                    </li>
                  );
                }}</For>
              </ul>
            </>}</Show>
            <div class="profile-feedback" role="status" title={props.feedback}>{props.feedback}</div>
          </Show>
        </div>
      </Dialog>
      <Dialog open={!!task()} title={task() ? t()[task()!.action] : ''} closeLabel={common().close} onClose={() => setTask(undefined)} footer={
        <>
          <Button variant="secondary" onClick={() => setTask(undefined)}>{common().cancel}</Button>
          <Button variant="danger" onClick={() => void confirm()}>{task() && t()[task()!.action]}</Button>
        </>
      }>
        <p class="profile-message">
          {task() && (task()!.action === 'delete' ? t().confirmDelete : t().confirmOverwrite).replace('{name}', () => task()!.profile.name)}
        </p>
      </Dialog>
    </>
  );
}
