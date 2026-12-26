import '@carrot/tokens/tokens.css';
import '@carrot/brand/fonts.css';
import '@carrot/ui/styles.css';
import './styles.css';
import favicon from '@carrot/brand/assets/icons/favicon.svg?url&no-inline';
import { Button, IconTerminal } from '@carrot/ui';
import { render } from '@solidjs/web';
import { createEffect, Show } from 'solid-js';
import { createGuest } from './socket';
import { labels } from './labels';

const language = navigator.language.split('-')[0];
const locale = language === 'zh' ? 'zh-Hans' : language === 'ko' ? 'ko' : 'en';
const t = labels[locale];
document.documentElement.lang = locale;
document.title = t.title;
const icon = document.createElement('link');
icon.rel = 'icon';
icon.href = favicon;
document.head.appendChild(icon);
const scheme = matchMedia('(prefers-color-scheme: dark)');
function updateTheme() {
  document.documentElement.dataset.theme = scheme.matches ? 'dark' : 'light';
}
updateTheme();
scheme.addEventListener('change', updateTheme);

function clock(seconds: number) {
  return [Math.floor(seconds / 60), seconds % 60].map(value => String(value).padStart(2, '0')).join(':');
}

function Guest() {
  const { session, joining, pending, result, error, closed, sending, duration, approvalTime, join, request, leave } = createGuest();
  const disabled = () => !session()?.control_granted || !!pending() || !!sending();
  let pin!: HTMLInputElement;
  let heading!: HTMLHeadingElement;
  createEffect(error, code => {
    if (code && !session() && pin?.isConnected) pin.focus();
  });
  createEffect(() => closed() ?? (session() ? 'ready' : undefined), state => {
    if (state) heading.focus();
  });

  return (
    <main class="guest">
      <h1 ref={heading} tabindex="-1"><IconTerminal />{t.title}</h1>
      <Show when={closed()} fallback={
        <>
          <p class="guest-hint">{t.scope}</p>
          <Show when={session()} fallback={
            <form autocomplete="off" onSubmit={event => {
              event.preventDefault();
              join(pin.value);
              pin.value = '';
            }}>
              <label for="guest-pin">{t.pin}</label>
              <div class="guest-row">
                <input id="guest-pin" ref={pin} required type="password" inputmode="numeric" pattern="[0-9]{6}"
                  size={6} maxlength={6} autocomplete="one-time-code" disabled={joining()}
                  aria-invalid={error() === 'forbidden' ? 'true' : undefined} aria-describedby={error() ? 'guest-error' : undefined} />
                <Button class="guest-join" type="submit" variant="primary" disabled={joining()}>
                  {joining() ? t.joining : t.join}
                </Button>
              </div>
            </form>
          }>{active =>
            <>
              <div class="guest-row">
                <span>{t.remaining}</span>
                <strong id="guest-time" role="timer" aria-label={t.remaining}>{clock(duration())}</strong>
                <Button class="guest-leave" variant="ghost" onClick={leave}>{t.leave}</Button>
              </div>
              <div id="guest-control" data-control={String(active().control_granted)} role="status">
                <p id="guest-mode" data-mode={active().permission_mode}>
                  {active().control_granted ? t[active().permission_mode] : t.waiting}
                </p>
              </div>
              <div class="guest-row guest-checks">
                <Button class="guest-status" disabled={disabled()} onClick={() => request('status')}>{t.status}</Button>
                <Button class="guest-size" disabled={disabled()} onClick={() => request('size')}>{t.size}</Button>
              </div>
              <div role="status">
                <Show when={sending()}>{t.sending}</Show>
                <Show when={pending()}>{item =>
                  <p id="guest-pending" data-action={item().action}>
                    {t[item().action]} · {t.pending} <span role="timer" aria-live="off">{clock(approvalTime())}</span>
                  </p>
                }</Show>
                <Show when={result()}>{item => {
                  const status = () => item().action === 'status';
                  const reading = () => item().outcome === 'approved' ? item().terminal : undefined;
                  return (
                    <div id="guest-result" data-action={item().action} data-outcome={item().outcome}
                      data-cols={reading()?.cols} data-rows={reading()?.rows}
                      data-alive={reading()?.alive?.toString()} data-clients={reading()?.clients}>
                      <strong>{t[item().action]}</strong> · {item().outcome === 'expired' ? t.expiredRequest
                        : item().outcome === 'approved' ? t.approved : t.rejected}
                      <Show when={reading()}>{value =>
                        <Show when={status()} fallback={
                          <p>{t.dimensions} <strong>{value().cols} × {value().rows}</strong></p>
                        }>
                          <p>{value().alive ? t.alive : t.idle} · {t.clients} <strong>{value().clients}</strong></p>
                        </Show>
                      }</Show>
                    </div>
                  );
                }}</Show>
              </div>
            </>
          }</Show>
        </>
      }>{reason =>
        <Show when={error() !== 'unavailable'}>
          <p id="guest-closed" role="status" data-reason={reason()}>{t[reason()]}</p>
        </Show>
      }</Show>
      <Show when={error()}>{code =>
        <p id="guest-error" data-code={code()} role="alert">
          {code() === 'forbidden' && session() ? t.denied : t[code()]}
        </p>
      }</Show>
    </main>
  );
}

render(() => <Guest />, document.getElementById('root')!);
