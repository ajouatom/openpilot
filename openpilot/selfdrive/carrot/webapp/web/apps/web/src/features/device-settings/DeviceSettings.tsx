import { For, Show, createSignal, onSettled } from 'solid-js';
import { useSearchParams } from '@solidjs/router';
import { PreferenceRow as Row } from '@/shared/ui/preference-row';
import { Button, Dialog, IconChevronRight, SelectField, Switch, Toast } from '@carrot/ui';
import { loadSystem, restartMockDevice, systemCatalog } from '@/entities/system';
import { maintenanceVersion } from '@/entities/maintenance';
import { deviceInfoValue } from './deviceInfo';
import { metricUnits, setMetricUnits } from '@/entities/settings-catalog';
import {
  deviceGroups,
  deviceLanguages,
  devicePreferences,
  setDevicePreference,
  networks,
  driveFlags,
  developerFlags,
  trainingPages,
} from '@/entities/vehicle';
import { locale, setLocale, t, type MessageKey } from '@/shared/i18n';
import { createToast } from '@/shared/lib/toast';
import './device.css';

const actions = ['dvReboot', 'dvRecalibrate', 'dvPower', 'dvGuide', 'dvCalibration', 'dvRegulatory'] as const;
const personalities = ['dvAggressive', 'dvStandard', 'dvRelaxed', 'dvMoreRelaxed'] as const;
type Flag = (typeof driveFlags)[number] | (typeof developerFlags)[number];
type Prompt = (typeof actions)[number] | 'AdbEnabled' | 'ExperimentalMode' | 'AlphaLongitudinalEnabled';

function DisabledActions(props: { items: MessageKey[] }) {
  return (
    <For each={props.items}>
      {(key) => (
        <li class="system-row">
          <Button variant="secondary" disabled>
            {t(key)}
          </Button>
        </li>
      )}
    </For>
  );
}

function DeviceInfo(props: { group: string }) {
  return (
    <For
      each={systemCatalog()
        ?.deviceInfo.find((g) => g.id === props.group)
        ?.rows.filter((row) => row.id !== 'imei')}
    >
      {(row) => (
        <Row label={row.label[locale()]}>
          <span class="system-row__side">{deviceInfoValue(row, locale())}</span>
        </Row>
      )}
    </For>
  );
}

function Network() {
  return (
    <>
      <For each={networks}>
        {(wifi) => (
          <Row label={wifi.ssid}>
            <span class="system-row__side">
              {t(wifi.connected ? 'dvConnected' : 'dvDisconnected')}
              <br />
              {t(wifi.secure ? 'dvSecure' : 'dvOpen')} ({wifi.signal}%)
            </span>
          </Row>
        )}
      </For>
      <DeviceInfo group="network" />
      <For each={['dvHotspot', 'dvRoaming', 'dvMetered'] as const}>
        {(key) => (
          <Row label={t(key)}>
            <Switch label={t(key)} checked={key === 'dvMetered'} disabled onChange={() => {}} />
          </Row>
        )}
      </For>
      <Row label={t('dvPassword')}>
        <span class="system-row__side">********</span>
      </Row>
      <DisabledActions items={['dvAdvanced', 'dvApn', 'dvHidden']} />
    </>
  );
}

export function DeviceSettings() {
  const [query, setQuery] = useSearchParams();
  const current = () => deviceGroups.find(({ id }) => id === query.group) ?? deviceGroups[0];
  const group = () => current().title;
  const [prompt, ask] = createSignal<Prompt | null>(null);
  const [page, turn] = createSignal(0);
  const toast = createToast();
  onSettled(() => {
    void loadSystem();
  });
  const title = () => {
    const id = prompt();
    return id ? t(id.startsWith('dv') ? (id as (typeof actions)[number]) : (`dv${id}` as MessageKey)) : '';
  };
  function changeFlag(flag: Flag, enabled: boolean) {
    if (flag === 'IsMetric') return setMetricUnits(enabled);
    if (
      enabled &&
      (flag === 'AdbEnabled' ||
        flag === 'AlphaLongitudinalEnabled' ||
        (flag === 'ExperimentalMode' && !devicePreferences().ExperimentalModeConfirmed))
    ) {
      ask(flag);
    } else setDevicePreference(flag, enabled);
  }
  function confirm() {
    const id = prompt();
    if (id === 'AdbEnabled' || id === 'AlphaLongitudinalEnabled' || id === 'ExperimentalMode') {
      setDevicePreference(id, true);
    }
    if (id === 'dvReboot' || id === 'dvRecalibrate') restartMockDevice();
    if (id === 'dvRecalibrate') setDevicePreference('calibrated', false);
    toast.show(t('dvDone', { action: title() }));
    ask(null);
  }
  function language(code: string) {
    setDevicePreference('LanguageSetting', code);
    if (code === 'en' || code === 'ko') setLocale(code);
    if (code.startsWith('zh')) setLocale('zh-Hans');
    toast.show(t('dvPending'));
  }
  const readOnly = () => group() === 'dvNetwork' || group() === 'dvSoftware';
  const detail = () => prompt() === 'dvCalibration' || prompt() === 'dvRegulatory';

  return (
    <section class="device-panel" aria-label={t('dvGroup')}>
      <SelectField
        label={t('dvGroup')}
        value={current().id}
        onChange={(id) => setQuery({ group: id }, { replace: true, scroll: false })}
        options={deviceGroups.map(({ id, title }) => ({ value: id, label: t(title) }))}
      />
      <p class="cw-supporting-text">{readOnly() ? t('dvReadOnly') : t('dvMock')}</p>
      <ul class="system-list preference-list">
        <Show when={group() === 'dvDevice'}>
          <DeviceInfo group="identity" />
          <Row label={t('dvLanguage')}>
            <SelectField
              label={t('dvLanguage')}
              value={devicePreferences().LanguageSetting || (locale() === 'zh-Hans' ? 'zh-CHS' : locale())}
              options={deviceLanguages}
              onChange={language}
            />
          </Row>
          <For each={actions}>
            {(action) => (
              <li>
                <button
                  type="button"
                  class="system-row system-row--button"
                  aria-haspopup="dialog"
                  onClick={() => {
                    turn(0);
                    ask(action);
                  }}
                >
                  <span class="system-row__copy">
                    <strong class="system-row__title">{t(action)}</strong>
                  </span>
                  <IconChevronRight class="cw-icon cw-icon--sm" aria-hidden="true" />
                </button>
              </li>
            )}
          </For>
          <DisabledActions items={['dvPair', 'dvCamera']} />
        </Show>
        <Show when={group() === 'dvNetwork'}>
          <Network />
        </Show>
        <Show when={group() === 'dvSoftware'}>
          <Row label={t('dvVersion')}>
            <span class="system-row__side">{maintenanceVersion()}</span>
          </Row>
          <DeviceInfo group="software" />
          <DisabledActions items={['dvCheck', 'dvInstall', 'dvBranch', 'dvUninstall']} />
        </Show>
        <Show when={group() === 'dvDeveloper'}>
          <li>
            <a class="system-row system-row--link" href="#/system/diagnostics?focus=ssh-keys">
              <span class="system-row__copy">
                <strong class="system-row__title">{t('dvSshKeys')}</strong>
              </span>
              <IconChevronRight class="cw-icon cw-icon--sm" aria-hidden="true" />
            </a>
          </li>
        </Show>
        <Show when={group() === 'dvToggles' || group() === 'dvDeveloper'}>
          <For each={group() === 'dvDeveloper' ? developerFlags : driveFlags}>
            {(flag: Flag) => (
              <Row label={t(`dv${flag}`)}>
                <Switch
                  label={t(`dv${flag}`)}
                  checked={flag === 'IsMetric' ? metricUnits() : devicePreferences()[flag]}
                  disabled={flag === 'JoystickDebugMode'}
                  onChange={(enabled) => changeFlag(flag, enabled)}
                />
              </Row>
            )}
          </For>
        </Show>
        <Show when={group() === 'dvToggles'}>
          <Row label={t('dvPersonality')}>
            <SelectField
              label={t('dvPersonality')}
              value={String(devicePreferences().LongitudinalPersonality)}
              options={personalities.map((key, index) => ({ value: String(index), label: t(key) }))}
              onChange={(value) => setDevicePreference('LongitudinalPersonality', Number(value))}
            />
          </Row>
        </Show>
      </ul>
      <Dialog
        wide={prompt() === 'dvGuide'}
        title={title()}
        open={!!prompt()}
        closeLabel={t('close')}
        onClose={() => ask(null)}
        footer={
          <Show when={!detail()}>
            <Show
              when={prompt() === 'dvGuide'}
              fallback={
                <>
                  <Button variant="secondary" onClick={() => ask(null)}>
                    {t('cancel')}
                  </Button>
                  <Button variant="primary" onClick={confirm}>
                    {t('settingsProfilesApply')}
                  </Button>
                </>
              }
            >
              <Button variant="secondary" disabled={page() === 0} onClick={() => turn(page() - 1)}>
                {t('dvPrevious')}
              </Button>
              <Button
                variant="primary"
                onClick={() => (page() + 1 === trainingPages.length ? ask(null) : turn(page() + 1))}
              >
                {page() + 1 === trainingPages.length ? t('close') : t('dvNext')}
              </Button>
            </Show>
          </Show>
        }
      >
        <Show
          when={prompt() === 'dvGuide'}
          fallback={
            <p>
              {prompt() === 'dvRegulatory'
                ? t('dvRegulatoryMock')
                : prompt() === 'dvCalibration'
                  ? devicePreferences().calibrated
                    ? systemCatalog()
                        ?.deviceInfo.flatMap((g) => g.rows)
                        .find((row) => row.id === 'mount')?.value[locale()]
                    : t('dvCalibrationReset')
                  : t('dvConfirm', { action: title() })}
            </p>
          }
        >
          <img
            class="device-guide"
            src={trainingPages[page()]}
            alt={t('dvImage', { page: page() + 1 })}
          />
          <p aria-live="polite">
            {page() + 1} / {trainingPages.length}
          </p>
        </Show>
      </Dialog>
      <Toast message={toast.message()} />
    </section>
  );
}
