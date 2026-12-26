import { For, Show, createMemo, createSignal } from 'solid-js';
import { Button, Dialog, IconCheck, SearchField, Toast } from '@carrot/ui';
import { restartMockDevice } from '@/entities/system';
import { currentVehicle, setVehicle, type Vehicle } from '@/entities/vehicle';
import { t } from '@/shared/i18n';
import { createToast } from '@/shared/lib/toast';
import { makers, normalize, searchVehicles } from './vehicleSearch';

export function VehiclePicker(props: { open: boolean; onClose: () => void }) {
  const [query, search] = createSignal('');
  const [maker, choose] = createSignal('');
  const [preview, select] = createSignal<Vehicle | null>(null);
  const [saved, save] = createSignal(false);
  const toast = createToast();
  const term = createMemo(() => normalize(query()));
  const browsing = () => !maker() && !term();
  const matches = createMemo(() => browsing() ? [currentVehicle()] : searchVehicles(maker(), term()));
  // Content changes in place inside the native dialog. Keep focus on the safe
  // option during confirmation and return to search when the list is replaced.
  function refocus() {
    requestAnimationFrame(() => {
      const dialog = document.querySelector<HTMLDialogElement>('dialog.vehicle-picker[open]');
      if (!dialog) return;
      const target = preview() ? '.cw-dialog__foot button' : 'input[type="search"]';
      dialog.querySelector<HTMLElement>(target)?.focus();
    });
  }
  function close(reboot = false) {
    if (saved() && reboot) restartMockDevice();
    if (saved()) toast.show(t(reboot ? 'dvRestarted' : 'dvPending'));
    props.onClose();
    choose('');
    search('');
    select(null);
    save(false);
  }
  return (
    <>
      <Dialog
        class="vehicle-picker"
        open={props.open}
        title={saved() ? t('dvReboot') : t('appVehicleTitle')}
        closeLabel={t('close')}
        onClose={() => close()}
        footer={
          <Show when={preview()}>
            <Button
              variant="secondary"
              onClick={() => {
                if (saved()) close();
                else {
                  select(null);
                  refocus();
                }
              }}
            >
              {saved() ? t('dvLater') : t('cancel')}
            </Button>
            <Button
              variant="primary"
              onClick={() => {
                if (saved()) return close(true);
                const vehicle = preview();
                if (vehicle) {
                  setVehicle(vehicle.id);
                  save(true);
                  refocus();
                }
              }}
            >
              {saved() ? t('dvReboot') : t('settingsProfilesApply')}
            </Button>
          </Show>
        }
      >
        <Show
          when={preview()}
          fallback={
            <>
              <Show when={maker()}>
                <Button
                  variant="ghost"
                  onClick={() => {
                    choose('');
                    search('');
                    refocus();
                  }}
                >
                  {t('dvMakers')} · {maker()}
                </Button>
              </Show>
              <SearchField
                autofocus={!matchMedia('(pointer: coarse)').matches}
                value={query()}
                onInput={search}
                placeholder={t('appVehicleSearchPlaceholder')}
                ariaLabel={t('appVehicleSearchPlaceholder')}
                clearLabel={t('clear')}
              />
              <Show when={matches().length} fallback={<p class="app-sheet-empty" role="status">{t('appVehicleEmpty')}</p>}>
                <ul class="app-sheet-list">
                  <For each={matches()}>
                    {(vehicle) => (
                      <li>
                        <button
                          type="button"
                          class="app-sheet-option"
                          aria-pressed={vehicle.id === currentVehicle().id ? 'true' : 'false'}
                          onClick={() => {
                            select(vehicle);
                            refocus();
                          }}
                        >
                          <span class="app-sheet-option__copy">
                            <span class="app-sheet-option__title">{vehicle.name}</span>
                            <Show when={vehicle.id === currentVehicle().id}>
                              <span class="app-sheet-option__meta">{t('appCurrentVehicle')}</span>
                            </Show>
                          </span>
                          <Show when={vehicle.id === currentVehicle().id}>
                            <IconCheck class="cw-icon cw-icon--sm" />
                          </Show>
                        </button>
                      </li>
                    )}
                  </For>
                  <Show when={browsing()}>
                    <For each={makers}>
                      {({ name, count }) => (
                        <li>
                          <button
                            type="button"
                            class="app-sheet-option"
                            onClick={() => {
                              choose(name);
                              search('');
                              refocus();
                            }}
                          >
                            <span class="app-sheet-option__title">{name}</span>
                            <span class="app-sheet-option__meta">{count}</span>
                          </button>
                        </li>
                      )}
                    </For>
                  </Show>
                </ul>
              </Show>
            </>
          }
        >
          <strong>{preview()?.name}</strong>
          <p class="cw-supporting-text">{preview()?.platform}</p>
          <p>{saved() ? t('dvRebootPrompt') : t('dvReplace', { name: currentVehicle().name })}</p>
        </Show>
      </Dialog>
      <Toast message={toast.message()} />
    </>
  );
}
