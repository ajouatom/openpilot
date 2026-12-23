import { createEffect, createMemo, createSignal, createUniqueId, For, Show } from 'solid-js';
import type { ProfileInfo, SettingsSnapshot } from '@carrot/protocol';
import { ActionMenu, type ActionMenuItem, Badge, Button, Dialog, registerDismissLayer, Spinner } from '@carrot/ui';
import type { Locale } from '@/shared/lib/shell-copy';
import { copy } from './labels';
import { ProfileGit } from './ProfileGit';
import { profileLabels } from './profileLabels';
import { createProfileSelection, ProfileOptions } from './ProfileOptions';
import type { ProfileTools } from './profiles';

const builtin = '__default';
type Panel =
  | { action: 'list' | 'create'; profile?: undefined }
  | { action: 'apply' | 'edit' | 'rename' | 'overwrite' | 'delete'; profile: ProfileInfo };

const cleanName = (name: string) => name.trim().replace(/\s+/g, ' ');

function savedTime(value: string, locale: Locale) {
  const date = new Date(value);
  return Number.isFinite(date.getTime()) ? date.toLocaleString(locale, {
    month: '2-digit', day: '2-digit', hour: '2-digit', minute: '2-digit', hour12: false,
  }) : '';
}

export function ProfilesDialog(props: {
  tools: ProfileTools; locale: Locale; snapshot: SettingsSnapshot; onClose: () => void;
}) {
  const t = () => profileLabels[props.locale];
  const common = () => copy[props.locale];
  const [panel, setPanel] = createSignal<Panel>({ action: 'list' });
  createEffect(() => props.tools, tools => {
    tools.show();
    return tools.close;
  });
  // The list already owns a route. Only its local actions need a temporary Back entry.
  createEffect(() => panel().action !== 'list', nested => nested ? registerDismissLayer(close) : undefined);
  const [name, setName] = createSignal('');
  const duplicateId = createUniqueId();
  let sheet!: HTMLDivElement;
  const index = () => props.tools.index();
  const profiles = createMemo(() => [...(index()?.profiles ?? [])]
    .sort((a, b) => Number(b.id === builtin) - Number(a.id === builtin)));
  const full = () => profiles().length - 1 >= (index()?.limit ?? 0);
  const label = (row: ProfileInfo) => row.id === builtin ? t().defaultName : row.name;
  const blocked = () => props.tools.busy() || !index()?.can_manage
    || (!!props.tools.error() && props.tools.error() !== 'invalid');
  const editingName = () => panel().action === 'create' || panel().action === 'rename';
  const duplicate = () => profiles().some(row => row.id !== panel().profile?.id
    && cleanName(label(row)).toLowerCase() === cleanName(name()).toLowerCase());
  const options = () => {
    const { action } = panel();
    return action === 'edit' || action === 'apply' ? action : undefined;
  };
  const selection = createProfileSelection(props, options, backToList);
  const title = () => {
    const page = panel();
    if (page.action === 'list') return t().title;
    if (page.action === 'edit' || page.action === 'apply') return label(page.profile);
    return t()[page.action];
  };

  function backToList() {
    const id = panel().profile?.id;
    if (!props.tools.error() || props.tools.error() === 'invalid') props.tools.clear();
    setPanel({ action: 'list' });
    queueMicrotask(() => {
      const row = Array.from(sheet.querySelectorAll<HTMLElement>('[data-profile]')).find(el => el.dataset.profile === id);
      const dialog = sheet.closest('dialog');
      const target = row?.querySelector<HTMLButtonElement>('button:enabled') ?? dialog?.querySelector<HTMLButtonElement>('button:enabled');
      target?.focus();
    });
  }

  function close() {
    if (panel().action === 'list') props.onClose();
    else if (!props.tools.busy()) backToList();
  }

  async function open(page: Panel) {
    if (blocked()) return;
    if (page.action === 'apply' || page.action === 'edit') {
      if (!await props.tools.preview(page.profile.id)) return;
    }
    selection.reset();
    setName(page.action === 'rename' ? page.profile.name : '');
    setPanel(page);
    queueMicrotask(() => {
      const field = sheet.querySelector<HTMLInputElement>('input[name="profile"]');
      (field ?? sheet.querySelector<HTMLElement>('button:enabled, input:enabled'))?.focus();
      field?.select();
    });
  }

  function actions(profile: ProfileInfo): ActionMenuItem[] {
    const items: ActionMenuItem[] = [
      { label: t().apply, onSelect: () => void open({ action: 'apply', profile }) },
    ];
    if (profile.id !== builtin) items.push(
      { label: t().edit, onSelect: () => void open({ action: 'edit', profile }) },
      { label: t().rename, onSelect: () => void open({ action: 'rename', profile }) },
      { label: t().overwrite, onSelect: () => void open({ action: 'overwrite', profile }) },
      { label: t().delete, tone: 'danger', separatorBefore: true, onSelect: () => void open({ action: 'delete', profile }) },
    );
    return items;
  }

  async function refresh() {
    const page = panel();
    await props.tools.refresh();
    if (props.tools.error()) return;
    // Keep an unsaved name only while the same target is still available.
    if (index()?.can_manage && (page.action === 'create' && !full()
      || page.action === 'rename' && profiles().some(row => row.id === page.profile.id && row.name === page.profile.name))) return;
    backToList();
  }

  const disabled = () => blocked() || (editingName() && (!cleanName(name()) || duplicate()
    || cleanName(name()) === panel().profile?.name || (panel().action === 'create' && full())));
  async function submit(event: SubmitEvent) {
    event.preventDefault();
    const page = panel();
    if (disabled() || page.action === 'list' || page.action === 'edit' || page.action === 'apply') return;
    if (await props.tools.mutate({
      action: page.action, id: page.profile?.id, name: editingName() ? cleanName(name()) : undefined,
    })) backToList();
  }

  return (
    <Dialog open backBehavior="route" title={title()} closeLabel={options() === 'edit' ? common().cancel : common().close}
      onClose={close} footer={options() && selection.actions()}
      headerActions={
        <Show when={panel().action === 'list' && index()?.can_manage}>
          <Button class="profile-add" size="sm" variant="ghost" disabled={blocked() || full()}
            onClick={() => void open({ action: 'create' })}>{t().add}</Button>
        </Show>
      }
    >
      <Show when={props.tools.busy()}><p role="status"><Spinner size="sm" /> {common().loading}</p></Show>
      <Show when={props.tools.error()}>{error =>
        <div class="app-prefs-group__actions">
          <p role="alert">{t()[error()]}</p>
          <Button size="sm" disabled={props.tools.busy()} onClick={() => void refresh()}>{common().refresh}</Button>
        </div>
      }</Show>
      <div class="app-prefs-group" ref={sheet}>
        <Show when={panel().action === 'list' && index()}>{data =>
          <>
            <Show when={!data().can_manage}><span class="cw-supporting-text">{common().readOnly}</span></Show>
            <Show when={data().can_manage && full()}><p class="cw-supporting-text">{t().limit}</p></Show>
            <ul class="app-sheet-list app-sheet-list--compact">
              <For each={profiles()}>{row => {
                const menu = () => t().actions.replace('{name}', () => label(row));
                return (
                  <li class="app-sheet-pair" data-profile={row.id}>
                    <div class="app-prefs-group">
                      <div class="app-prefs-group__actions">
                        <strong class="app-sheet-option__title">{label(row)}</strong>
                        <Show when={row.matches}><Badge tone="accent">{t().matches}</Badge></Show>
                      </div>
                      <span class="cw-supporting-text">
                        {row.id === builtin ? t().defaultHint : savedTime(row.updated_at, props.locale)}
                      </span>
                      <Show when={row.id !== builtin && row.git}>{git =>
                        <ProfileGit git={git()} locale={props.locale} />
                      }</Show>
                    </div>
                    <Show when={data().can_manage}>
                      <ActionMenu label={menu()} menuLabel={menu()} items={blocked() ? [] : actions(row)} />
                    </Show>
                  </li>
                );
              }}</For>
            </ul>
          </>
        }</Show>
        <Show when={options()}>
          <ProfileOptions selection={selection} tools={props.tools} snapshot={props.snapshot} locale={props.locale} />
        </Show>
        <Show when={panel().action !== 'list' && !options()}>
          <form class="app-prefs-group" data-action={panel().action} onSubmit={submit}>
            <Show when={editingName()} fallback={
              <p class="app-sheet-option__title">
                {(panel().action === 'delete' ? t().confirmDelete : t().confirmOverwrite)
                  .replace('{name}', () => panel().profile?.name ?? '')}
              </p>
            }>
              <label class="cw-search-field">
                <span class="cw-visually-hidden">{t().name}</span>
                <input name="profile" class="cw-search-field__input" type="text" autocomplete="off" required
                  value={name()} maxlength={index()?.name_limit} placeholder={t().name} disabled={props.tools.busy()}
                  aria-invalid={duplicate() ? 'true' : undefined} aria-describedby={duplicate() ? duplicateId : undefined}
                  onInput={event => setName(event.currentTarget.value)} />
              </label>
              <Show when={duplicate()}><p id={duplicateId} role="alert">{t().duplicate}</p></Show>
            </Show>
            <div class="app-prefs-group__actions">
              <Button size="sm" variant="ghost" disabled={props.tools.busy()} onClick={backToList}>{common().cancel}</Button>
              <Button size="sm" type="submit" variant={panel().action === 'delete' ? 'danger' : 'primary'} disabled={disabled()}>
                {editingName() ? common().save : title()}
              </Button>
            </div>
          </form>
        </Show>
      </div>
    </Dialog>
  );
}
