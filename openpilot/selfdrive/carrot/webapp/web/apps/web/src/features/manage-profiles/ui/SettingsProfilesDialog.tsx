import { For, Show, createSignal, createUniqueId } from 'solid-js';
import { ActionMenu, Badge, Button, Dialog, type ActionMenuItem } from '@carrot/ui';
import {
  currentProfile,
  defaultProfile,
  DEFAULT_PROFILE_ID,
  PROFILE_NAME_MAX_LENGTH,
  profileChangeCount,
  profileNameTaken,
  renameProfile,
  saveProfile,
  settingsProfiles,
  type SettingProfile,
} from '@/entities/settings-catalog';
import { locale, t } from '@/shared/i18n';
import './profiles.css';

export interface SettingsProfilesDialogProps {
  open: boolean;
  onClose: () => void;
  feedback?: string;
  onToast: (message: string) => void;
  onManage: (profile: SettingProfile, action: 'overwrite' | 'delete', restoreFocus: () => void) => void;
  onApply: (profile: SettingProfile) => void;
  onEditProfile: (profileId: string) => void;
}

function formatSavedTime(epochSec: number, activeLocale: string): string {
  const date = new Date(epochSec * 1000);
  if (!Number.isFinite(date.getTime())) return '';
  try {
    return date.toLocaleString(activeLocale, {
      month: '2-digit',
      day: '2-digit',
      hour: '2-digit',
      minute: '2-digit',
      hour12: false,
    });
  } catch {
    return '';
  }
}

export function SettingsProfilesDialog(props: SettingsProfilesDialogProps) {
  const [editor, setEditor] = createSignal<SettingProfile | 'new' | null>(null);
  const [name, setName] = createSignal('');
  const duplicateId = createUniqueId();
  let sheet!: HTMLDivElement;
  const renaming = () => {
    const entry = editor();
    return entry && entry !== 'new' ? entry.id : undefined;
  };
  const conflict = () => profileNameTaken(name(), renaming());

  const startEditor = (entry: SettingProfile | 'new') => {
    setName(entry === 'new' ? '' : entry.name);
    setEditor(entry);
    queueMicrotask(() => {
      const field = sheet.querySelector('input');
      field?.focus();
      field?.select();
    });
  };
  const showList = (focusId = renaming()) => {
    setEditor(null);
    setName('');
    // A saved or removed snapshot replaces the old row, including its menu trigger.
    queueMicrotask(() => {
      const row = Array.from(sheet.querySelectorAll<HTMLElement>('.profile-row'))
        .find((el) => el.dataset.profile === focusId);
      const target = row?.querySelector('button') ?? sheet.closest('dialog')?.querySelector<HTMLButtonElement>('.profile-add');
      target?.focus();
    });
  };
  const save = (event: SubmitEvent) => {
    event.preventDefault();
    const id = renaming();
    const saved = id ? renameProfile(id, name()) : saveProfile(name());
    if (!saved) return;
    showList(saved.id);
    props.onToast(t(id ? 'settingsProfilesRenamedToast' : 'settingsProfilesSavedToast', { name: saved.name }));
  };

  return (
    <Dialog
      open={props.open}
      class="profiles-dialog"
      title={editor() ? t(renaming() ? 'settingsProfilesRename' : 'settingsProfilesSave') : t('settingsProfilesTitle')}
      closeLabel={t(editor() ? 'cancel' : 'close')}
      onClose={() => editor() ? showList() : props.onClose()}
      headerActions={
        <Show when={!editor()}>
          <Button class="profile-add" variant="ghost" size="sm" onClick={() => startEditor('new')}>
            {t('settingsProfilesAdd')}
          </Button>
        </Show>
      }
    >
      <div class="profile-sheet" ref={sheet}>
        <Show when={editor()}>
          <form class={renaming() ? 'profile-rename' : 'profile-create'} onSubmit={save}>
            <input
              type="text"
              class="profile-create__input"
              aria-label={t(renaming() ? 'settingsProfilesRename' : 'settingsProfilesNameLabel')}
              aria-invalid={conflict() ? 'true' : undefined}
              aria-describedby={conflict() ? duplicateId : undefined}
              maxlength={PROFILE_NAME_MAX_LENGTH}
              value={name()}
              placeholder={t('settingsProfilesNamePlaceholder')}
              onInput={(event) => setName(event.currentTarget.value)}
            />
            <Show when={conflict()}>
              <p id={duplicateId} role="alert">{t('settingsProfilesDuplicate')}</p>
            </Show>
            <div class="profile-form__actions">
              <Button variant="ghost" size="sm" onClick={() => showList()}>{t('cancel')}</Button>
              <Button type="submit" variant="primary" size="sm" disabled={!name().trim() || conflict()}>
                {t('save')}
              </Button>
            </div>
          </form>
        </Show>
        <Show when={!editor()}>
          <ul class="profile-list">
            <For each={[defaultProfile(), ...settingsProfiles()]}>
              {(profile) => {
                let title!: HTMLElement;
                const builtin = profile.id === DEFAULT_PROFILE_ID;
                const active = () => currentProfile().id === profile.id;
                const changed = () => active() && profileChangeCount(profile) > 0;
                const canApply = () => !active() || changed();
                const menuLabel = () => t('settingsProfilesActions', { name: profile.name });
                const actions = (): ActionMenuItem[] => {
                  const items: ActionMenuItem[] = [];
                  if (canApply()) {
                    items.push({
                      label: t('settingsProfilesApply'),
                      onSelect: () => {
                        // The default row loses its only action after applying.
                        if (builtin) title.focus({ preventScroll: true });
                        props.onApply(profile);
                      },
                    });
                  }
                  if (builtin) return items;
                  items.push(
                    {
                      label: t('settingsProfilesEditOptions'),
                      onSelect: () => {
                        props.onClose();
                        props.onEditProfile(profile.id);
                      },
                    },
                    { label: t('settingsProfilesRename'), onSelect: () => startEditor(profile) },
                    { label: t('settingsProfilesOverwrite'), onSelect: () => props.onManage(profile, 'overwrite', () => showList(profile.id)) },
                    {
                      label: t('settingsProfilesDelete'),
                      tone: 'danger',
                      separatorBefore: true,
                      onSelect: () => props.onManage(profile, 'delete', () => showList()),
                    },
                  );
                  return items;
                };
                return (
                  <li
                    class="profile-row"
                    data-profile={profile.id}
                    data-default={builtin ? 'true' : undefined}
                    data-active={active() ? 'true' : 'false'}
                  >
                    <div class="profile-row__head">
                      <div class="profile-row__identity">
                        <strong class="profile-row__name" title={profile.name} ref={title} tabindex="-1">{profile.name}</strong>
                        <Show when={!canApply()}>
                          <Badge class="profile-row__active" tone="accent">{t('settingsProfilesActive')}</Badge>
                        </Show>
                      </div>
                      <span class="profile-row__meta">
                        {changed() ? t('settingsProfilesUnsaved') : builtin
                          ? t('settingsProfilesDefaultHint') : formatSavedTime(profile.updatedAt, locale())}
                      </span>
                    </div>
                    <Show when={!builtin || canApply()}>
                      <ActionMenu class="profile-actions" label={menuLabel()} menuLabel={menuLabel()} items={actions()} />
                    </Show>
                  </li>
                );
              }}
            </For>
          </ul>
        </Show>
        <Show when={props.open && !editor()}>
          <div class="profile-feedback" role="status" title={props.feedback}>{props.feedback}</div>
        </Show>
      </div>
    </Dialog>
  );
}
