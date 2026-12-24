import { createSignal, For, Show } from 'solid-js';
import type { SettingsSnapshot } from '@carrot/protocol';
import type { Locale } from '@/shared/lib/shell-copy';
import '@/shared/ui/system-card';
import { PreferenceRow } from '@/shared/ui/preference-row';
import { copy } from '../settings/labels';
import { editableSetting, type SaveSetting } from '../settings/edits';
import { ValueField, type Value } from '../settings/ValueField';

const fields = ['ClusterNaviMapType', 'ClusterNaviMapTheme'] as const;
const labels = {
  ko: { ClusterNaviMapType: '지도 종류', ClusterNaviMapTheme: '지도 테마', shared: '지도 설정은 외부 HUD 설정과 공유합니다.' },
  en: { ClusterNaviMapType: 'Map type', ClusterNaviMapTheme: 'Map theme', shared: 'Map preferences are shared with the external HUD.' },
  'zh-Hans': { ClusterNaviMapType: '地图类型', ClusterNaviMapTheme: '地图主题', shared: '地图设置与外部 HUD 共用。' },
};

export function NavigationDisplay(props: { snapshot: SettingsSnapshot; locale: Locale; save: SaveSetting }) {
  const t = () => labels[props.locale];
  const messages = () => copy[props.locale];
  const [feedback, setFeedback] = createSignal<'saving' | Awaited<ReturnType<SaveSetting>>>();
  const busy = () => feedback() === 'saving';
  const notice = () => {
    const result = feedback();
    return result && result !== 'replaced' ? messages()[result] : '';
  };
  // The control already shows a saved value. Only a problem needs a visible line.
  const quiet = () => !feedback() || busy() || feedback() === 'saved';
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
            <PreferenceRow label={t()[name]} help={!writable() ? messages().readOnly : name === 'ClusterNaviMapType' ? t().shared : undefined}>
              <Show when={props.snapshot.items[name] && value() != null}
                fallback={<span class="cw-supporting-text">{messages().unavailable}</span>}>
                <ValueField name={name} label={t()[name]} snapshot={props.snapshot} locale={props.locale}
                  value={value()} disabled={!writable()} change={next => void change(name, next)} />
              </Show>
            </PreferenceRow>
          );
        }}</For>
      </ul>
      <p role="status" class={quiet() ? 'cw-visually-hidden' : 'cw-supporting-text'}>{notice()}</p>
    </section>
  );
}
