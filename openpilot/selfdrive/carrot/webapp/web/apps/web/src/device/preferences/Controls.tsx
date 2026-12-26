import { Show, onCleanup } from 'solid-js';
import type { JSX } from '@solidjs/web';
import type { WebPreferences } from '@carrot/protocol';
import { Button, NumberField, SelectField, Spinner, Switch } from '@carrot/ui';
import type { Locale } from '@/shared/lib/shell-copy';
import { LoadingRows } from '@/shared/ui/loading';
import { PreferenceRow } from '@/shared/ui/preference-row';
import { displayMode } from '../drive/display';
import { toolsLabels } from '../drive/tools-labels';
import type { createPlayback } from '../sound';
import { preferenceLabels } from './labels';
import type { PreferencesSource } from '@carrot/device-entry';

type Context = { source: PreferencesSource; locale: Locale };
const modes = ['normal', 'crop'] as const;
const tabs = ['events', 'graphs', 'sensors', 'advanced'] as const;

function Group(props: Context & {
  title: string;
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
      <h2 class="cw-section-title">{props.title}</h2>
      <Show when={source.data()}>{data =>
        <ul class="system-list preference-list">{props.children(data, disabled)}</ul>
      }</Show>
      <Show when={status() === 'loading' && !source.data()}><LoadingRows label={t().loading} rows={2} /></Show>
      <Show when={failed()} fallback={
        <p class="cw-supporting-text" role="status">
          <Show when={local() && status() === 'saving'}><Spinner size="sm" /> {t().saving}</Show>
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

type PlaybackOptions = { drive: false; sound?: never } | { drive: true; sound: ReturnType<typeof createPlayback> };

export function PlaybackPreferences(props: Context & PlaybackOptions) {
  const t = () => preferenceLabels[props.locale];
  const tools = () => toolsLabels[props.locale];
  const { save } = props.source;
  const { sound } = props;
  if (sound) onCleanup(sound.stopSample);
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
      <Group source={props.source} locale={props.locale} title={t().drive}
        fields={['web_sound_volume', 'vision_display_mode']}>
        {(data, disabled) => <>
          <PreferenceRow label={t().display}>
            <SelectField label={t().display} value={displayMode(data().vision_display_mode)} disabled={disabled()}
              options={modes.map(value => ({ value, label: t()[value] }))}
              onChange={value => {
                const mode = modes.find(mode => mode === value);
                if (mode) void save('vision_display_mode', mode);
              }} />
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
