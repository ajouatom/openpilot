import { createSignal, For, Show } from 'solid-js';
import type { SettingsSnapshot } from '@carrot/protocol';
import type { Locale } from '@/shared/lib/shell-copy';
import { PreferenceRow } from '@/shared/ui/preference-row';
import { copy } from '../settings/labels';
import { editableSetting, type SaveSetting } from '../settings/SettingEditor';
import { ValueField, type Value } from '../settings/ValueField';

const fields = ['ClusterNaviMapType', 'ClusterNaviMapTheme'] as const;
const labels = {
  ko: { ClusterNaviMapType: '지도 종류', ClusterNaviMapTheme: '지도 테마', note: '변경하면 외부 내비가 다시 연결됩니다.' },
  en: { ClusterNaviMapType: 'Map type', ClusterNaviMapTheme: 'Map theme', note: 'Changing either setting reconnects external navigation.' },
  'zh-Hans': { ClusterNaviMapType: '地图类型', ClusterNaviMapTheme: '地图主题', note: '更改任一选项后，外部导航将重新连接。' },
};

export function NavigationDisplay(props: { snapshot: SettingsSnapshot; locale: Locale; save: SaveSetting }) {
  const t = () => labels[props.locale];
  const messages = () => copy[props.locale];
  const [feedback, setFeedback] = createSignal<'saving' | Awaited<ReturnType<SaveSetting>>>();
  const busy = () => feedback() === 'saving';
  const notice = () => {
    const result = feedback();
    return result ? messages()[result] : '';
  };
  async function change(name: typeof fields[number], value: Value) {
    const current = editableSetting(props.snapshot, name);
    if (!current || busy() || props.snapshot.values[name] === value) return;
    setFeedback('saving');
    setFeedback(await props.save(name, value, current.version));
  }
  return (
    <section class="app-prefs-group">
      <ul class="system-list preference-list">
        <For each={fields}>{name => {
          const value = () => props.snapshot.values[name];
          const writable = () => !!editableSetting(props.snapshot, name);
          return (
            <PreferenceRow label={t()[name]} help={writable() ? undefined : messages().readOnly}>
              <Show when={props.snapshot.items[name] && value() != null}
                fallback={<span class="cw-supporting-text">{messages().unavailable}</span>}>
                <ValueField name={name} label={t()[name]} snapshot={props.snapshot} locale={props.locale}
                  value={value()} original={value()} disabled={busy() || !writable()} change={next => void change(name, next)} />
              </Show>
            </PreferenceRow>
          );
        }}</For>
      </ul>
      <p class="cw-supporting-text">{t().note}</p>
      <p role="status" class="cw-supporting-text">{notice()}</p>
    </section>
  );
}
