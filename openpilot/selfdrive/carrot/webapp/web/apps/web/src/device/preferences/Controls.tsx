import { Show, onCleanup } from 'solid-js';
import type { JSX } from '@solidjs/web';
import type { WebPreferences } from '@carrot/protocol';
import { Button, NumberField, SelectField, Spinner, Switch } from '@carrot/ui';
import { LOCALES, type Locale } from '@/shared/lib/shell-copy';
import { PreferenceRow } from '@/shared/ui/preference-row';
import { toolsLabels } from '../drive/tools-labels';
import type { createPlayback } from '../sound';
import { preferenceLabels } from './labels';
import type { PreferencesSource } from '@carrot/device-entry';

type Context = { source: PreferencesSource; locale: Locale };
const modes = ['normal', 'fit', 'crop'] as const;
const tabs = ['events', 'graphs', 'sensors', 'advanced'] as const;

function Group(props: Context & {
  title?: string;
  hideTitle?: boolean;
  fields: readonly (keyof WebPreferences)[];
  children: (data: () => WebPreferences, disabled: () => boolean) => JSX.Element;
}) {
  const { source } = props;
  const t = () => preferenceLabels[props.locale];
  const status = () => source.status();
  const local = () => !source.data() || props.fields.some(key => key === source.lastField());
  const disabled = () => !source.writable() || status() === 'loading' || status() === 'saving';
  const failed = () => status() === 'loadError' || (status() === 'saveError' && local());
  return (
    <section class="app-prefs-group" aria-label={props.title}>
      <Show when={props.title && !props.hideTitle}><h2 class="cw-section-title">{props.title}</h2></Show>
      <Show when={source.data()}>{data =>
        props.title ? <ul class="system-list preference-list">{props.children(data, disabled)}</ul>
          : props.children(data, disabled)
      }</Show>
      <Show when={failed()} fallback={
        <p class="cw-supporting-text" role="status">
          <Show when={status() === 'loading' || (local() && status() === 'saving')}>
            <Spinner size="sm" /> {status() === 'loading' ? t().loading : t().saving}
          </Show>
          <Show when={local() && status() === 'saved'}>{t().saved}</Show>
          <Show when={status() === 'ready' && !source.writable()}>{t().readOnly}</Show>
        </p>
      }>
        <div class="app-prefs-group__actions">
          <p role="alert">{status() === 'loadError' ? t().loadError : t().unknown}</p>
          <Button size="sm" onClick={source.refresh}>{t().retry}</Button>
        </div>
      </Show>
    </section>
  );
}

export function Languages(props: Context & { selected?: Locale; choose: (next?: Locale) => void }) {
  const t = () => preferenceLabels[props.locale];
  return (
    <div class="app-prefs-group">
      <span class="app-prefs-group__label">{t().browserLanguage}</span>
      <SelectField label={t().browserLanguage} value={props.selected ?? ''}
        options={[{ value: '', label: t().follow }, ...LOCALES.map(item => ({ value: item.id, label: item.name }))]}
        onChange={value => props.choose(LOCALES.find(item => item.id === value)?.id)} />
      <Group source={props.source} locale={props.locale} fields={['web_language']}>
        {(data, disabled) =>
          <>
            <span class="app-prefs-group__label">{t().webLanguage}</span>
            <SelectField label={t().webLanguage} value={data().web_language} disabled={disabled()}
              options={[{ value: '', label: t().automatic },
                ...LOCALES.map(item => ({ value: item.id === 'zh-Hans' ? 'zh' : item.id, label: item.name }))]}
              onChange={value => {
                if (value === '' || value === 'ko' || value === 'en' || value === 'zh')
                  void props.source.save('web_language', value);
              }} />
          </>}
      </Group>
    </div>
  );
}

type PlaybackOptions = { drive: false; sound?: never } | { drive: true; sound: ReturnType<typeof createPlayback> };

export function PlaybackPreferences(props: Context & PlaybackOptions) {
  const t = () => preferenceLabels[props.locale];
  const tools = () => toolsLabels[props.locale];
  const { save } = props.source;
  const { sound } = props;
  if (sound) onCleanup(sound.stopSample);
  async function changeSound(enabled: boolean) {
    // Unlock during the gesture. Playback still follows the saved preference.
    if (enabled) sound?.unlock();
    const saved = await save('web_sound_enabled', enabled);
    if (!saved && enabled && !props.source.data()?.web_sound_enabled) sound?.stopSample();
  }
  return (
    <Show when={props.drive} fallback={
      <Group source={props.source} locale={props.locale} title={t().replay}
        fields={['replay_hud_visible', 'replay_insights_tab']}>
        {(data, disabled) => <>
          <PreferenceRow label={t().hud}>
            <Switch label={t().hud} checked={data().replay_hud_visible} disabled={disabled()}
              onChange={value => void save('replay_hud_visible', value)} />
          </PreferenceRow>
          <PreferenceRow label={t().tab}>
            <SelectField label={t().tab} value={data().replay_insights_tab} disabled={disabled()}
              options={tabs.map(value => ({ value, label: t()[value] }))}
              onChange={value => {
                const tab = tabs.find(tab => tab === value);
                if (tab) void save('replay_insights_tab', tab);
              }} />
          </PreferenceRow>
        </>}
      </Group>
    }>
      <Group source={props.source} locale={props.locale} title={t().drive} hideTitle
        fields={['web_sound_enabled', 'web_sound_volume', 'vision_display_mode']}>
        {(data, disabled) => <>
          <PreferenceRow label={t().display}>
            <SelectField label={t().display} value={data().vision_display_mode} disabled={disabled()}
              options={modes.map(value => ({ value, label: t()[value] }))}
              onChange={value => {
                const mode = modes.find(mode => mode === value);
                if (mode) void save('vision_display_mode', mode);
              }} />
          </PreferenceRow>
          <PreferenceRow label={t().sound}>
            <Switch label={t().sound} checked={data().web_sound_enabled} disabled={disabled()} onChange={changeSound} />
          </PreferenceRow>
          <PreferenceRow label={t().volume}>
            <NumberField size="sm" label={t().volume} unit="%" min={0} max={100} step={1}
              value={Math.round(Number(data().web_sound_volume) * 100)} disabled={disabled()}
              decreaseLabel={t().decrease} increaseLabel={t().increase} invalidLabel={t().invalid}
              cancelLabel={t().cancel} applyLabel={t().apply} closeLabel={t().close}
              onChange={value => void save('web_sound_volume', (value / 100).toFixed(2))} />
          </PreferenceRow>
          {sound && (
            <li class="system-row">
              <span class="system-row__copy cw-supporting-text" role="status" data-playback={sound.status()}>
                {tools()[sound.status()]}
              </span>
              <div class="app-prefs-group__actions">
                <Show when={data().web_sound_enabled && (sound.status() === 'blocked' || sound.status() === 'failed')}>
                  <Button size="sm" onClick={sound.unlock}>{tools().resume}</Button>
                </Show>
                <Show when={sound.status() !== 'unsupported'}>
                  <Button size="sm" onClick={sound.sample}>{tools().sample}</Button>
                </Show>
              </div>
            </li>
          )}
        </>}
      </Group>
    </Show>
  );
}
