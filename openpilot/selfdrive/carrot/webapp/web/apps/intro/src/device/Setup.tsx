import { createEffect, createMemo, Match, Show, Switch } from 'solid-js';
import type { IntroContext } from '@carrot/device-entry';
import { Button, IconButton, IconMoon, IconSun, SkipLink, Spinner } from '@carrot/ui';
import { badgeUrl, emblemLinePaperUrl } from '@/shared/brand';
import { BrandLockup } from '@/shared/ui/Brand';
import { createFlow, type IntroFlow, type Step } from './flow';
import { CarPicker, ControlPicker, Review, Welcome } from './Choices';
import { RestoreStep } from './RestoreStep';
import { copy, type Copy } from './labels';
import './setup.css';

const titles = {
  welcome: 'welcome.title', car: 'car.title', hda: 'hda.title', control: 'control.title',
  restore: 'restore.title', legal: 'legal.title', review: 'review.title', skip: 'skipTitle', done: 'drive.title',
} satisfies Record<Step, keyof Copy>;

function Actions(props: { flow: IntroFlow; t: Copy }) {
  const flow = props.flow;
  const saving = () => flow.step() === 'skip' || flow.step() === 'review';
  const problem = () => {
    const status = flow.receipt()?.status;
    return status && status !== 'saved' ? props.t[status] : '';
  };
  return (
    <Show when={!flow.receipt()} fallback={
      <div class="intro-load-error">
        <div class="intro-error" role="alert" data-result={flow.receipt()?.status}>
          <p>{problem()}</p>
          <Show when={flow.receipt()?.result}>{result =>
            <>
              <Show when={result().applied.length}><p>{props.t.savedItems} · {result().applied.join(', ')}</p></Show>
              <Show when={result().failed.length}><p>{props.t.failedItems} · {result().failed.join(', ')}</p></Show>
              <Show when={result().history_failed}><p>{props.t.history}</p></Show>
            </>
          }</Show>
        </div>
        <Button class="intro-retry" onClick={flow.retry}>{props.t.retry}</Button>
      </div>
    }>
      <div class="intro-actions intro-actions--split">
        <Button class="intro-back" variant="ghost" disabled={flow.busy()} onClick={flow.back}>{props.t['common.back']}</Button>
        <Switch>
          <Match when={!saving()}>
            <Button class="intro-next" variant="primary" disabled={!flow.canAdvance()} onClick={flow.next}>
              {flow.step() === 'legal' ? props.t['legal.ack'] : props.t['common.next']}
            </Button>
          </Match>
          <Match when={flow.preview}>
            <a class="cw-btn cw-btn--primary intro-preview-done" href="/drive">{props.t['review.previewDone']}</a>
          </Match>
          <Match when={flow.writable}>
            <Button class={flow.step() === 'skip' ? 'intro-confirm-skip' : 'intro-apply'}
              variant="primary" disabled={flow.busy()} onClick={() => void flow.submit()}>
              {flow.busy() ? props.t['review.applying'] : flow.step() === 'skip' ? props.t.confirmSkip : props.t.apply}
            </Button>
          </Match>
        </Switch>
      </div>
    </Show>
  );
}

export function Setup(ctx: IntroContext) {
  const flow = createFlow(ctx);
  const t = createMemo(() => copy(ctx.locale));
  const ready = () => flow.preview || !!flow.state();
  const title = () => ready() ? t()[titles[flow.step()]] : t().appName;
  const number = () => flow.steps().indexOf(flow.step()) + 1;
  const count = () => flow.steps().length;
  const returning = () => flow.state()?.should_show === false;
  const lead = () => {
    if (!ready() || (!flow.preview && !flow.writable)) return;
    switch (flow.step()) {
      case 'welcome': return flow.state()?.reason === 'in_progress' ? t().interrupted
        : returning() ? t().returning : t()['welcome.lead'];
      case 'car': return t()[flow.maker() ? 'car.chooseModelLead' : 'car.lead'];
      case 'hda': return t()['hda.lead'].replace('{car}', () => flow.vehicle()?.name ?? '');
      case 'control': return t()['control.lead'];
    }
  };
  let heading: HTMLHeadingElement;
  createEffect(flow.step, (_, previous) => {
    if (previous !== undefined) {
      window.scrollTo(0, 0);
      heading?.focus({ preventScroll: true });
    }
  });
  createEffect(title, value => { document.title = ready() ? value + ' · ' + t().appName : value; });
  return (
    <div class="intro-shell">
      <SkipLink targetId="intro-heading" label={t()['common.skipToContent']} />
      <div class="intro-stage" aria-hidden="true">
        <img class="intro-stage__glyph" src={emblemLinePaperUrl} alt="" width="818" height="591" draggable={false} />
        <img class="intro-stage__badge" src={badgeUrl} alt="" width="1024" height="1024" draggable={false} />
      </div>
      <div class="intro-panel">
        <header class="intro-top">
          <BrandLockup label={t()['common.logoAlt']} class="intro-brand" />
          <div class="intro-top__meta">
            <Show when={flow.preview}><span class="intro-preview">{t()['common.preview']}</span></Show>
            <Show when={ready() && flow.step() !== 'done' && (flow.preview || flow.writable)}>
              <span class="intro-progress" role="progressbar" aria-valuemin="0" aria-valuenow={number()}
                aria-valuemax={count()} aria-label={t()['common.progressLabel']
                  .replace('{current}', String(number())).replace('{total}', String(count()))}>
                {number()} / {count()}
              </span>
            </Show>
            <IconButton class="intro-theme-toggle" onClick={ctx.toggleTheme}
              label={t()[ctx.dark ? 'common.themeToLight' : 'common.themeToDark']}>
              <Show when={ctx.dark} fallback={<IconMoon />}><IconSun /></Show>
            </IconButton>
          </div>
        </header>
        <div class="intro-main">
          <div class="intro-content">
            <section class="intro-step" data-step={ready() ? flow.step() : 'loading'} aria-busy={flow.busy() ? 'true' : 'false'}>
              <Show when={ready() && flow.step() === 'welcome'}>
                <div class="intro-welcome__badge" aria-hidden="true">
                  <img src={badgeUrl} alt="" width="1024" height="1024" draggable={false} />
                </div>
              </Show>
              <header class="intro-step__head">
                <h1 class="intro-title" id="intro-heading" tabindex="-1" ref={el => { heading = el; }}>{title()}</h1>
                <Show when={lead()}>{text => <p class="intro-lead">{text()}</p>}</Show>
              </header>
              <Switch>
                <Match when={flow.readError()}>
                  <p class="intro-error" role="alert">{t().loadError}</p>
                  <Button class="intro-retry" onClick={flow.retry}>{t().retry}</Button>
                  <a class="cw-btn cw-btn--ghost" href="/drive">{t().web}</a>
                </Match>
                <Match when={!ready()}>
                  <p class="intro-status" role="status"><Spinner size="sm" />{t().loading}</p>
                </Match>
                <Match when={!flow.preview && !flow.writable}>
                  <p class="intro-note">{t().unsupported}</p>
                  {ctx.vehicleSummary}
                  <a class="cw-btn cw-btn--ghost" href="/drive">{t().web}</a>
                </Match>
                <Match when={flow.step() === 'welcome'}>
                  <Welcome ctx={ctx} flow={flow} t={t()} />
                </Match>
                <Match when={flow.step() === 'done'}>
                  <p role="status">{t().pending}</p>
                  <Show when={flow.historyFailed()}><p class="intro-error" role="alert">{t().history}</p></Show>
                  <a class="cw-btn cw-btn--primary" href="/">{t().web}</a>
                </Match>
                <Match when={flow.step() === 'skip' && returning()}>
                  <p role="status">{t().returning}</p>
                  <Button class="intro-back" onClick={flow.back}>{t()['common.back']}</Button>
                </Match>
                <Match when={true}>
                  <Switch>
                    <Match when={flow.step() === 'car'}><CarPicker ctx={ctx} flow={flow} t={t()} /></Match>
                    <Match when={flow.step() === 'hda' || flow.step() === 'control'}>
                      <ControlPicker ctx={ctx} flow={flow} t={t()} />
                    </Match>
                    <Match when={flow.step() === 'restore'}>
                      <Show when={flow.recompare()}><p class="intro-note" role="status">{t().recompare}</p></Show>
                      <RestoreStep locale={ctx.locale} preview={flow.preview} features={ctx.features}
                        selection={flow.backup()} onChange={flow.setBackup} disabled={flow.busy()} />
                    </Match>
                    <Match when={flow.step() === 'legal'}>
                      <div class="intro-legal">
                        <p>{t()['legal.p1']}</p>
                        <p>{t()['legal.p2']}</p>
                        <p>{t()['legal.p3']}</p>
                      </div>
                    </Match>
                    <Match when={flow.step() === 'review'}><Review ctx={ctx} flow={flow} t={t()} /></Match>
                    <Match when={flow.step() === 'skip'}><p class="intro-lead">{t().skipInfo}</p></Match>
                  </Switch>
                  <Actions flow={flow} t={t()} />
                </Match>
              </Switch>
            </section>
          </div>
        </div>
      </div>
    </div>
  );
}
