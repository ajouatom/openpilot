import '@carrot/brand/fonts.css';
import '@carrot/tokens/tokens.css';
import '@carrot/ui/styles.css';
import './assets/catalog.css';
import './assets/examples.css';
import emblem from '@carrot/brand/assets/mark/carrot-emblem-square.svg';
import favicon from '@carrot/brand/assets/icons/favicon.svg';
import { SkipLink } from '@carrot/ui';
import { createSignal, For } from 'solid-js';
import { render } from '@solidjs/web';
import { examples, UI_COMPONENT_META } from './examples';

const icon = document.createElement('link');
icon.rel = 'icon';
icon.href = favicon;
document.head.append(icon);

const root = document.documentElement;
const [light, setLight] = createSignal(root.dataset.theme === 'light');
const [high, setHigh] = createSignal(root.dataset.contrast === 'high');

function toggleTheme() {
  const next = !light();
  root.dataset.theme = next ? 'light' : 'dark';
  setLight(next);
  try { localStorage.setItem('cw-tokens-theme', root.dataset.theme); } catch {}
}

function toggleContrast() {
  const next = !high();
  if (next) root.dataset.contrast = 'high';
  else delete root.dataset.contrast;
  setHigh(next);
  try { localStorage.setItem('cw-tokens-contrast', next ? 'high' : 'normal'); } catch {}
}

render(() => <>
  <SkipLink label="본문으로 건너뛰기" targetId="main" />
  <header class="docs-topbar">
    <div class="docs-topbar__left">
      <a class="docs-brand" href="./">
        <img class="docs-brand__mark" src={emblem} alt="" width="24" height="24" />
        <span class="docs-brand__name">Carrot Web</span>
        <span class="docs-brand__sep" aria-hidden="true">/</span>
        <span class="docs-brand__crumb">Design System</span>
      </a>
    </div>
    <nav class="docs-topbar__nav tool-switch" aria-label="데모 전환">
      <a href="#solid" aria-current="page">라이브 카탈로그</a>
      <a href="../../web/dist/">Carrot Web</a>
      <a href="../../intro/dist/">Intro</a>
    </nav>
    <div class="docs-topbar__actions">
      <button type="button" class="docs-theme-btn" data-contrast-toggle aria-pressed={high() ? 'true' : 'false'}
        onClick={toggleContrast}>고대비</button>
      <button type="button" class="docs-theme-btn" data-theme-toggle onClick={toggleTheme}>
        {light() ? '다크로 보기' : '라이트로 보기'}
      </button>
    </div>
  </header>
  <main class="tool-shell" id="main" tabindex="-1">
    <section id="solid">
      <header class="tool-panel__head">
        <div class="tool-panel__head-main">
          <h1>Solid 컴포넌트 {UI_COMPONENT_META.length}종</h1>
          <p>제품과 같은 패키지를 사용합니다.</p>
        </div>
      </header>
      <For each={UI_COMPONENT_META}>{(meta) => {
        const example = examples[meta.name];
        const Demo = example.render;
        return <section class="live-example">
          <h2 id={'live-' + meta.slug}><a href={'#live-' + meta.slug}>{meta.name}</a></h2>
          <p><code>@carrot/ui</code> · {meta.status} · {meta.summary}</p>
          <p>주요 API <code>{example.api}</code></p>
          <div data-live-demo={meta.slug}><Demo /></div>
        </section>;
      }}</For>
    </section>
  </main>
</>, document.getElementById('gallery')!);
