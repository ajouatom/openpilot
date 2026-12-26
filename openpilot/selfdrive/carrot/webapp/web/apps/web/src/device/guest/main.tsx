import '@carrot/tokens/tokens.css';
import '@carrot/brand/fonts.css';
import '@carrot/ui/styles.css';
import '../terminal/terminal.css';
import './styles.css';
import favicon from '@carrot/brand/assets/icons/favicon.svg?url&no-inline';
import { Button, IconTerminal } from '@carrot/ui';
import { render } from '@solidjs/web';
import { createEffect, Show } from 'solid-js';
import { createGuest } from './socket';
import { labels } from './labels';
import { Session } from './Session';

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

function Guest() {
  const guest = createGuest();
  const { session, joining, error, closed, join } = guest;
  let pin!: HTMLInputElement;
  let heading!: HTMLHeadingElement;
  createEffect(error, code => {
    if (code && !session() && pin?.isConnected) pin.focus();
  });
  createEffect(closed, reason => {
    if (reason && heading?.isConnected) heading.focus();
  });

  return (
    <Show when={!session()} fallback={<Session guest={guest} labels={t} />}>
      <div class="guest-page">
        <main class="guest">
          <h1 ref={heading} tabindex="-1"><IconTerminal />{t.title}</h1>
          <Show when={closed()} fallback={
            <>
              <p class="guest-hint">{t.scope}</p>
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
            </>
          }>{reason =>
            <Show when={error() !== 'unavailable'}>
              <p id="guest-closed" role="status" data-reason={reason()}>{t[reason()]}</p>
            </Show>
          }</Show>
          <Show when={error()}>{code =>
            <p id="guest-error" data-code={code()} role="alert">{guest.tries() ? t.denied(guest.tries()) : t[code()]}</p>
          }</Show>
        </main>
      </div>
    </Show>
  );
}

render(() => <Guest />, document.getElementById('root')!);
