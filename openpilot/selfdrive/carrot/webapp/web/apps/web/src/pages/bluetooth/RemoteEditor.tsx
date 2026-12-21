import { For, Show, createEffect, createSignal, onCleanup } from 'solid-js';
import { Button, Dialog, SelectField, Switch } from '@carrot/ui';
import {
  actions, remotes, bluetoothStatus, canConfigure, defaults, deviceState, gestures, saveProfile, temporary, token,
  type Action, type Gesture, type Profile, type Remote, type RemoteKey,
} from '@/entities/bluetooth';
import { t } from '@/shared/i18n';

const keyLabels = {
  extra: 'depthLearned', up: 'bluetoothUp', down: 'bluetoothDown', center: 'bluetoothCenter',
  left: 'bluetoothLeft', right: 'bluetoothRight', '1': 'bluetoothOne', '2': 'bluetoothTwo',
} as const;
const pressLabels = { single: 'bluetoothSingle', double: 'bluetoothDouble', long: 'bluetoothLong' } as const;
const actionLabel = (value: Action) =>
  t(`bluetooth${value[0].toUpperCase()}${value.slice(1)}` as `bluetooth${Capitalize<Action>}`);

export function RemoteEditor(props: { remote: Remote; launch: boolean; onLaunched: () => void }) {
  const remote = props.remote;
  const [open, setOpen] = createSignal(false);
  const [discard, setDiscard] = createSignal(false);
  const [draft, setDraft] = createSignal<Profile>(defaults(remote));
  const [selected, select] = createSignal<RemoteKey>(remote.keys[0]);
  const buttons = () => {
    const known: RemoteKey[] = [...(draft().profile === 'j6' ? remotes[0].keys : remote.keys)];
    if ('extra' in draft().mapping) known.push('extra');
    return known;
  };
  const [dirty, setDirty] = createSignal(false);
  const [saved, setSaved] = createSignal(false);
  const [testing, setTesting] = createSignal(false);
  const [result, setResult] = createSignal<Gesture | null>(null);
  let expiry: number | undefined;
  const paired = () => deviceState(remote.id);
  const canTest = () => canConfigure() && paired()?.connected && !dirty();
  const enabled = (press: Gesture) => press === 'single' || draft()[press];
  const binding = (press: Gesture) => draft().mapping[token(selected(), press)] ?? 'none';
  const stop = () => {
    window.clearTimeout(expiry);
    setTesting(false);
    setResult(null);
  };
  onCleanup(() => window.clearTimeout(expiry));
  const start = () => {
    if (!canTest()) return;
    setTesting(true);
    expiry = window.setTimeout(stop, 120_000);
  };
  const edit = (changes: Partial<Profile>) => {
    if (!canConfigure()) return;
    stop();
    setDraft({ ...draft(), ...changes });
    setDirty(true);
    setSaved(false);
  };
  const show = () => {
    setDraft(paired()?.profile ?? defaults(remote));
    select(remote.keys[0]);
    setDirty(false);
    setSaved(false);
    setDiscard(false);
    setOpen(true);
  };
  createEffect(() => props.launch, (launch) => {
    if (launch) {
      show();
      props.onLaunched();
    }
  });
  const close = () => {
    stop();
    if (dirty() && !discard()) setDiscard(true);
    else if (discard()) setDiscard(false);
    else setOpen(false);
  };
  const save = () => {
    if (saveProfile(remote.id, draft())) {
      setDirty(false);
      setSaved(true);
    }
  };
  return (
    <>
      <Button size="sm" variant="secondary" aria-haspopup="dialog"
        aria-label={`${t('bluetoothDetails')} · ${remote.name}`} onClick={show}>
        {t('bluetoothDetails')}
      </Button>
      <Dialog
        wide
        class="bt-editor"
        open={open()}
        title={remote.name}
        closeLabel={t('close')}
        onClose={close}
        footer={
          <Show when={!discard()} fallback={
            <>
              <Button size="sm" variant="secondary" onClick={() => setDiscard(false)}>{t('cancel')}</Button>
              <Button size="sm" variant="danger" onClick={() => setOpen(false)}>{t('bluetoothDiscard')}</Button>
            </>
          }>
            <Button variant="secondary" size="sm" onClick={close}>{t('close')}</Button>
            <Button variant="primary" size="sm" disabled={!dirty() || !canConfigure()} onClick={save}>{t('save')}</Button>
          </Show>
        }
      >
        <Show when={!discard()} fallback={<p class="cw-section-label" role="alert">{t('bluetoothDiscardBody')}</p>}>
          <div class="bt-stack">
            <p class="cw-supporting-text">{t('bluetoothMock')}</p>
            <Show when={!canConfigure()}>
              <p role="status" class="cw-section-label">
                {t(bluetoothStatus().setupAllowed ? 'bluetoothEnableHint' : 'bluetoothBlocked')}
              </p>
            </Show>
            <div class="bt-toggle">
              <span class="cw-section-label">{t('bluetoothMapping')}</span>
              <Switch checked={draft().enabled} label={t('bluetoothMapping')} disabled={!canConfigure()}
                onChange={(enabled) => edit({ enabled })} />
            </div>
            <div class="bt-binding-grid">
              <div class="bt-stack">
                <div class="bt-field">
                  <span class="cw-section-label">{t('depthInputProfile')}</span>
                  <SelectField label={t('depthInputProfile')} value={draft().profile}
                    disabled={!canConfigure()}
                    options={[{ value: 'j6', label: 'Yiser-J6' }, { value: 'generic', label: t('depthGeneric') }]}
                    onChange={(value) => {
                      select(remote.keys[0]);
                      edit(defaults(remote, value === 'j6' ? 'j6' : 'generic'));
                    }} />
                </div>
                <div class="bt-field">
                  <span class="cw-section-label">{t('bluetoothButton')}</span>
                  <SelectField label={t('bluetoothButton')} value={selected()}
                    options={buttons().map((key) => ({ value: key, label: t(keyLabels[key]) }))}
                    onChange={(key) => { select(key as RemoteKey); setResult(null); }} />
                </div>
                <p class="cw-supporting-text">{t('bluetoothGestures')}</p>
                <Button size="sm" variant="weak" disabled={!canConfigure()}
                  onClick={() => { select(remote.keys[0]); edit(defaults(remote)); }}>{t('bluetoothDefaults')}</Button>
              </div>
              <div class="bt-stack">
                <For each={gestures}>
                  {(press) => (
                    <div class="bt-field">
                      <div class="bt-toggle">
                        <span class="cw-section-label">{t(pressLabels[press])}</span>
                        <Show when={press !== 'single'}>
                          <Switch label={t(pressLabels[press])} checked={enabled(press)}
                            disabled={!canConfigure()} onChange={(checked) => edit({ [press]: checked })} />
                        </Show>
                      </div>
                      <SelectField
                        label={`${t(keyLabels[selected()])} · ${t(pressLabels[press])}`}
                        value={binding(press)}
                        options={actions.map((value) => ({ value, label: actionLabel(value) }))}
                        disabled={!enabled(press) || !canConfigure()}
                        onChange={(action) => edit({ mapping: {
                          ...draft().mapping, [token(selected(), press)]: action as Action,
                        } })}
                      />
                    </div>
                  )}
                </For>
              </div>
            </div>
            <p class="cw-section-label" role="status">
              {dirty() ? t(selected() === 'extra' ? 'depthLearnHelp' : 'bluetoothDirty') : saved() ? t(temporary() ? 'bluetoothTemporary' : 'bluetoothSaved') : ''}
            </p>
            <section class="bt-stack bt-test" aria-label={t('bluetoothTest')}>
              <p class="cw-supporting-text">{t(testing() ? 'bluetoothTestActive' : 'bluetoothTestHint')}</p>
              <Show when={!draft().enabled}>
                <p class="cw-supporting-text">{t('bluetoothPreviewOnly')}</p>
              </Show>
              <div class="bt-actions">
                <Button variant="secondary" size="sm" disabled={!canTest()} onClick={() => testing() ? stop() : start()}>
                  {t(testing() ? 'bluetoothStop' : 'bluetoothTest')}
                </Button>
                <Show when={testing()}>
                  <Show when={!('extra' in draft().mapping)}>
                    <Button size="sm" variant="secondary" onClick={() => {
                      edit({ mapping: { ...draft().mapping, extra: 'none' } });
                      select('extra');
                    }}>{t('depthLearn')}</Button>
                  </Show>
                  <For each={gestures}>
                    {(press) => (
                      <Button size="sm" variant="weak" disabled={!enabled(press)}
                        onClick={() => { if (canTest() && enabled(press)) setResult(press); }}>
                        {t(pressLabels[press])}
                      </Button>
                    )}
                  </For>
                </Show>
              </div>
              <Show when={result()}>
                {(press) => (
                  <output class="cw-section-label">
                    {t('bluetoothResult', {
                      button: t(keyLabels[selected()]), press: t(pressLabels[press()]),
                      action: actionLabel(binding(press())),
                    })}
                  </output>
                )}
              </Show>
            </section>
          </div>
        </Show>
      </Dialog>
    </>
  );
}
