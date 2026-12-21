import { DetailHeader } from '@/shared/ui/detail-header';
import { For, Show, createSignal, onCleanup } from 'solid-js';
import { Button, ProgressBar, SelectField, Switch } from '@carrot/ui';
import { ConfirmActionDialog } from '@/features/confirm-action';
import {
  account, acceleration, canGrant, check, commands, deadline, device, endSession, finishPair,
  grants, lifetime, listener, pending, scenario, scenarios, session, setDeadline, setDevice,
  setListener, setPending, setScenario, simulate, speed, startPair, type Command,
} from '@/entities/assistant';
import { t } from '@/shared/i18n';
import './assistant.css';

const labels = { settings: 'asSettings', drive: 'asDrive', tools: 'asTools' } as const;
const connected = () => session() === 'linked' || session() === 'screen';
const status = () => t(`as${session()}` as const);

function Pairing() {
  const [now, setNow] = createSignal(Date.now());
  const [confirm, setConfirm] = createSignal(false);
  const timer = window.setInterval(() => { if (deadline()) setNow(Date.now()); }, 1000);
  onCleanup(() => window.clearInterval(timer));
  const remaining = () => Math.max(0, Math.ceil((deadline() - now()) / 1000));
  const time = () => `${Math.floor(remaining() / 60)}:${String(remaining() % 60).padStart(2, '0')}`;
  const offline = () => scenario() === 'offline';
  return (
    <section class="as-panel" aria-labelledby="as-connect">
      <h2 class="cw-section-title" id="as-connect">{t('asPairTitle')}</h2>
      <details>
        <summary>{t('asSetup')}</summary>
        <p class="cw-supporting-text">{t('asGuide')}</p>
        <p class="cw-supporting-text">{t('asApprovals')}</p>
      </details>
      <Show when={offline()}><p role="status">{t('asRetry')}</p></Show>
      <div class="as-actions">
        <Button variant={remaining() ? 'secondary' : 'primary'} disabled={offline()}
          onClick={() => { setNow(Date.now()); startPair(); }}>{t(remaining() ? 'asRenew' : 'asPair')}</Button>
        <Show when={connected() || deadline() !== 0}>
          <Button variant="secondary" aria-haspopup="dialog" onClick={() => setConfirm(true)}>{t('asEnd')}</Button>
        </Show>
      </div>
      <Show when={deadline() !== 0}>
        <Show when={remaining() > 0} fallback={<p role="status">{t('asCodeExpired')}</p>}>
          <strong>{t('asCode', { time: time() })}</strong>
          <ProgressBar ariaLabel={t('asPairTitle')} max={lifetime} value={remaining()} />
          <p class="cw-supporting-text">{t('asCodeHint')}</p>
          <h3 class="cw-section-label">{t('asAccount')}</h3>
          <p class="cw-supporting-text">{t('asScopeHint')}</p>
          <For each={grants}>{(key) =>
            <div class="as-row">
              <span>{t(labels[key])}</span>
              <Switch label={t('asChat') + ' · ' + t(labels[key])} checked={pending()[key]}
                onChange={(value) => setPending((state) => ({ ...state, [key]: value }))} />
            </div>}
          </For>
          <div class="as-actions">
            <Button variant="primary" disabled={offline()} onClick={() => finishPair(false)}>{t('asApprove')}</Button>
            <Button variant="secondary" disabled={offline()} onClick={() => finishPair(true)}>{t('asSkip')}</Button>
            <Button variant="ghost" onClick={() => setDeadline(1)}>{t('asExpire')}</Button>
            <Button variant="ghost" onClick={() => setDeadline(0)}>{t('cancel')}</Button>
          </div>
        </Show>
      </Show>
      <details>
        <summary>{t('asDetails')}</summary>
        <div class="as-stack">
          <strong>{status()}</strong>
          <Show when={connected()}>
            <For each={grants}>{(key) =>
              <span>{t(labels[key])} · {t(account()[key] ? 'asAllow' : 'asDeny')}</span>}
            </For>
            <Show when={!offline()}>
              <span>{t('asPoll', { seconds: device().drive ? 1 : 3 })}</span>
            </Show>
            <Button variant="secondary" onClick={() => endSession(true)}>{t('asSessionEnd')}</Button>
          </Show>
        </div>
      </details>
      <ConfirmActionDialog open={confirm()} title={t('asEnd')} body={t('asEndHint')}
        confirmLabel={t('asEnd')} cancelLabel={t('cancel')} onClose={() => setConfirm(false)}
        onConfirm={() => { setConfirm(false); endSession(false); }} />
    </section>
  );
}

function DeviceAccess() {
  return (
    <section class="as-panel" aria-labelledby="as-permissions">
      <h2 class="cw-section-title" id="as-permissions">{t('asAccess')}</h2>
      <span class="cw-section-label">{t('asScenario')}</span>
      <SelectField label={t('asScenario')} value={scenario()}
        options={Object.entries(scenarios).map(([value, key]) => ({ value, label: t(key) }))}
        onChange={(value) => setScenario(value as keyof typeof scenarios)} />
      <Show when={!canGrant()}><p class="cw-supporting-text" role="status">{t('asParkFirst')}</p></Show>
      <For each={grants}>{(key) =>
        <div class="as-row">
          <div>
            <span>{t(labels[key])}</span>
            <Show when={connected()}>
              <p class="cw-supporting-text">{t('asChat')} · {t(account()[key] ? 'asAllow' : 'asDeny')}</p>
            </Show>
          </div>
          <Switch label={t(labels[key])} checked={device()[key]} disabled={!canGrant() && !device()[key]}
            onChange={(value) => setDevice((state) => ({ ...state, [key]: value }))} />
        </div>}
      </For>
    </section>
  );
}

function VoiceTest() {
  const [chat, setChat] = createSignal(false);
  const [command, setCommand] = createSignal<Command>('find');
  const [result, setResult] = createSignal<ReturnType<typeof simulate> | null>(null);
  const feedback = () => {
    const key = result();
    return key ? t(key, { value: acceleration(), speed: speed() }) : '';
  };
  const [confirm, setConfirm] = createSignal(false);
  const run = () => {
    setConfirm(false);
    setResult(simulate(command(), chat()));
  };
  return (
    <section class="as-panel" aria-labelledby="as-voice">
      <h2 class="cw-section-title" id="as-voice">{t('asVoice')}</h2>
      <p class="cw-supporting-text">{t('asHint')}</p>
      <div class="as-row">
        <span>{t('asListener')}</span>
        <Switch label={t('asListener')} checked={listener()} onChange={(value) => { setListener(value); setResult(null); }} />
      </div>
      <span class="cw-section-label">{t('asRoute')}</span>
      <SelectField label={t('asRoute')} value={chat() ? 'chat' : 'phone'}
        options={[{ value: 'phone', label: t('asPhone') }, { value: 'chat', label: t('asChat') }]}
        onChange={(value) => { setChat(value === 'chat'); setResult(null); }} />
      <span class="cw-section-label">{t('asChoose')}</span>
      <SelectField label={t('asChoose')} value={command()}
        options={Object.entries(commands).map(([value, [key]]) => ({ value, label: t(key) }))}
        onChange={(value) => { setCommand(value as Command); setResult(null); }} />
      <Button variant="primary" onClick={() => {
        if (!check(command(), chat()) && (command() === 'restart' || command() === 'upload')) setConfirm(true);
        else run();
      }}>{t('asRun')}</Button>
      <div role="status" class="as-result">
        <Show when={result()}>
          <p class="cw-section-label">{t('asLast')}</p>
          <p>{feedback()}</p>
        </Show>
      </div>
      <ConfirmActionDialog open={confirm()} title={t(commands[command()][0])} body={t('asConfirm')}
        confirmLabel={t('asRun')} cancelLabel={t('cancel')} onClose={() => setConfirm(false)} onConfirm={run} />
    </section>
  );
}

export function AssistantPage() {
  return (
    <div class="cw-page as-page">
      <DetailHeader back="#/system/diagnostics" backLabel={t('destinationBack')} title={t('asTitle')}>
        <span class="cw-supporting-text detail-header__meta" role="status">{status()}</span>
      </DetailHeader>
      <p class="cw-supporting-text">{t('asMock')}</p>
      <div class="as-layout">
        <div class="as-stack"><Pairing /><DeviceAccess /></div>
        <VoiceTest />
      </div>
    </div>
  );
}
