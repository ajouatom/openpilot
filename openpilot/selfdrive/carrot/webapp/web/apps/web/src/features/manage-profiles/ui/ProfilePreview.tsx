import { createEffect, createMemo, createSignal, For, Show } from 'solid-js';
import { Button, Checkbox, Dialog } from '@carrot/ui';
import {
  applySelectedProfile, canRestore, catalogSignal, formatSettingValue, itemTitle, profileChanges, requiresRestart,
  type SettingProfile,
} from '@/entities/settings-catalog';
import { locale, t } from '@/shared/i18n';
import './profiles.css';

export function ProfilePreview(props: {
  profile: SettingProfile | null;
  onClose: () => void;
  onResult: (message: string) => void;
}) {
  const skipped = () => Object.keys(props.profile?.values ?? {}).filter((name) =>
    !canRestore(name) || !catalogSignal()?.itemByName[name]).length;
  const [selected, setSelected] = createSignal<string[]>([]);
  const [failed, setFailed] = createSignal<readonly string[]>([]);
  const changes = createMemo(() => {
    const rows = props.profile ? profileChanges(props.profile) : [];
    return failed().length ? rows.filter(({ name }) => failed().includes(name)) : rows;
  });
  const [applied, setApplied] = createSignal(0);
  createEffect(() => props.profile, (profile) => {
    setSelected(profile ? profileChanges(profile).map((row) => row.name) : []);
    setFailed([]);
    setApplied(0);
  });
  const commit = () => {
    const profile = props.profile;
    if (!profile || !selected().length) return;
    const result = applySelectedProfile(profile.id, selected());
    const count = applied() + result.count;
    setApplied(count);
    setFailed(result.failed);
    if (result.failed.length) {
      setSelected([...result.failed]);
      return;
    }
    props.onClose();
    props.onResult(result.complete
      ? t('settingsProfilesAppliedToast', { name: profile.name, count })
      : t('settingDepthPartial', { count }));
  };

  return (
    <Dialog open={Boolean(props.profile)} class="confirm-action profile-preview" title={t('settingsProfilesApplyNow')}
      closeLabel={t('close')} onClose={props.onClose}
      footer={<>
        <Button variant="secondary" onClick={props.onClose}>{t('cancel')}</Button>
        <Button variant="primary" disabled={!selected().length} onClick={commit}>
          {failed().length ? t('retry') : t('settingsProfilesApply')}
        </Button>
      </>}
    >
      <p class="confirm-action__message">
        {t('settingsProfilesApplyConfirm', { name: props.profile?.name ?? '', count: selected().length })}
      </p>
      <Show when={failed().length}>
        <p role="alert">{t('settingDepthPartial', { count: applied() })} · {t('settingDepthFailed', { count: failed().length })}</p>
      </Show>
      <Show when={skipped()}><p class="cw-supporting-text">{t('settingDepthSkipped', { count: skipped() })}</p></Show>
      <div class="profile-preview__list">
        <Checkbox checked={selected().length === changes().length} label={t('settingDepthSelect')}
          description={t('settingDepthSelected', { selected: selected().length, total: changes().length })}
          indeterminate={selected().length > 0 && selected().length < changes().length}
          onChange={(checked) => setSelected(checked ? changes().map(({ name }) => name) : [])} />
        <For each={changes()}>
          {(change) => {
            const item = () => catalogSignal()!.itemByName[change.name];
            const display = (value: string | number) => formatSettingValue(item(), value, locale());
            return (
              <Checkbox label={itemTitle(item(), locale())}
                description={[`${display(change.previous)} → ${display(change.next)}`,
                  requiresRestart(item()) ? t('settingDepthRestart') : '', failed().includes(change.name) ? t('retry') : '',
                ].filter(Boolean).join(' · ')}
                checked={selected().includes(change.name)}
                onChange={(checked) => setSelected((before) => checked ? [...before, change.name] : before.filter((n) => n !== change.name))}
              />
            );
          }}
        </For>
      </div>
    </Dialog>
  );
}
