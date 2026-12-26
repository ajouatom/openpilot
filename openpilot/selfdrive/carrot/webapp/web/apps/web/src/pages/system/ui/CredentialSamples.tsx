import { For, Show, createSignal } from 'solid-js';
import { Button, SelectField } from '@carrot/ui';
import { ConfirmActionDialog } from '@/features/confirm-action';
import { t } from '@/shared/i18n';
import { account, accounts, publicSample, savePublic, secret, setAccount, setSecret } from '@/features/diagnostic-report';

function RemoveSample(props: { name: string; remove: () => void }) {
  const [open, setOpen] = createSignal(false);
  return (
    <>
      <Button variant="secondary" size="sm" onClick={() => setOpen(true)} aria-haspopup="dialog"
        aria-label={`${t('depthRemove')} · ${props.name}`}>{t('depthRemove')}</Button>
      <ConfirmActionDialog open={open()} title={t('depthRemove')} body={t('depthConfirm', { name: props.name })}
        cancelLabel={t('cancel')} confirmLabel={t('depthRemove')} onClose={() => setOpen(false)}
        onConfirm={() => { setOpen(false); props.remove(); }} />
    </>
  );
}

export function SshManager() {
  const [draft, setDraft] = createSignal(account() ?? accounts[0]);
  const [notice, setNotice] = createSignal<'depthInvalid' | 'depthNoKeys' | 'depthValid' | 'depthRefreshed' | 'depthSaved' | 'depthRemoved' | null>(null);
  const validate = () => {
    if (!/^[A-Za-z0-9](?:[A-Za-z0-9-]{0,37}[A-Za-z0-9])?$/.test(draft().name)) setNotice('depthInvalid');
    else if (!draft().fingerprints.length) setNotice('depthNoKeys');
    else setNotice('depthValid');
  };
  return (
    <div class="diag-depth">
      <p class="cw-section-label">{t('depthCurrent')} · {account()?.name ?? t('depthMissing')}</p>
      <p class="cw-supporting-text">{t('depthSamples')}</p>
      <Show when={account()}>
        {(current) => (
          <>
            <ul><For each={current().fingerprints}>{(value) => <li><code>{value}</code></li>}</For></ul>
            <div class="system-actions">
              <Button size="sm" variant="secondary" onClick={() => { setDraft(current()); setNotice('depthRefreshed'); }}>
                {t('depthRefresh')}
              </Button>
              <RemoveSample name={current().name} remove={() => { setAccount(null); setNotice('depthRemoved'); }} />
            </div>
          </>
        )}
      </Show>
      <span class="cw-supporting-text">{t('depthAccount')}</span>
      <SelectField label={t('depthAccount')} value={draft().name}
        options={accounts.map(({ name }) => ({ value: name, label: name }))}
        onChange={(value) => { setDraft(accounts.find((item) => item.name === value) ?? accounts[0]); setNotice(null); }} />
      <div class="system-actions">
        <Button size="sm" variant="secondary" onClick={validate}>{t('depthValidate')}</Button>
        <Button size="sm" variant="primary" disabled={notice() !== 'depthValid' || draft() === account()}
          onClick={() => { setAccount(draft()); setNotice('depthSaved'); }}>{t(account() ? 'depthReplace' : 'depthAdd')}</Button>
      </div>
      <Show when={notice()}>{(key) => <p role="status">{t(key())}</p>}</Show>
      <Show when={notice() === 'depthValid'}>
        <p class="cw-supporting-text">{draft().fingerprints.join(' / ')}</p>
      </Show>
    </div>
  );
}

function TokenEditor(props: { kind: 'public' | 'secret' }) {
  const isPublic = props.kind === 'public';
  const name = () => t(isPublic ? 'depthPublic' : 'depthSecret');
  const current = isPublic ? publicSample : secret;
  const [draft, setDraft] = createSignal(current() ?? 'A');
  const [result, setResult] = createSignal<'valid' | 'invalid' | 'saved' | 'removed' | null>(null);
  const check = () => setResult(['A', 'B'].includes(draft()) ? 'valid' : 'invalid');
  const save = (value: string | null) => {
    if (isPublic) savePublic(value);
    else setSecret(value);
    setResult(value ? 'saved' : 'removed');
  };
  return (
    <section class="diag-depth" aria-label={name()}>
      <h3 class="cw-section-title">{name()} · {current() ? t('depthSample', { id: current()! }) : t('systemMapboxMissing')}</h3>
      <SelectField label={name()} value={draft()} onChange={(id) => { setDraft(id); setResult(null); }}
        options={[
          ...['A', 'B'].map((id) => ({ value: id, label: t('depthSample', { id }) })),
          { value: 'empty', label: t('depthEmpty') }, { value: 'invalid', label: t('depthBadSample') },
        ]} />
      <div class="system-actions">
        <Button size="sm" variant="secondary" onClick={check}>{t('depthValidate')}</Button>
        <Button size="sm" variant="primary" disabled={result() !== 'valid' || current() === draft()}
          onClick={() => save(draft())}>{t(current() ? 'depthReplace' : 'depthAdd')}</Button>
        <Show when={current()}><RemoveSample name={name()} remove={() => save(null)} /></Show>
      </div>
      <Show when={result()}>
        <p role="status">{result() === 'invalid' ? t('depthTokenError') :
          t(result() === 'valid' ? 'depthValid' : result() === 'removed' ? 'depthRemoved' : 'depthSaved')}</p>
      </Show>
    </section>
  );
}

export function MapboxManager() {
  return (
    <>
      <p class="cw-supporting-text">{t('depthSamples')} {t('depthFormatOnly')}</p>
      <div class="diag-columns">
        <TokenEditor kind="public" />
        <TokenEditor kind="secret" />
      </div>
    </>
  );
}
