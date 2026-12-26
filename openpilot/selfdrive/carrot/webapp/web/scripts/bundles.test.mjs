import assert from 'node:assert/strict';
import test from 'node:test';
import { bundleGuard, checkModule } from './bundle-guard.mjs';
import { inspectText } from './outputs.mjs';

test('only the device entry can import the protocol, only demos can import fixtures', () => {
  assert.throws(() => bundleGuard('production'));
  checkModule('device', 'apps/web/src/entities/terminal/options.ts');
  checkModule('device', 'apps/web/src/features/select-destination/destination-picker.css');
  assert.throws(() => checkModule('device', 'apps/web/src/entities/terminal/index.ts'));
  for (const path of ['packages/device-entry/src/discovery.ts', 'packages/protocol/src/preferences.ts', 'apps/web/src/device/main.tsx']) {
    assert.throws(() => checkModule('demo', path));
    checkModule('device', path);
  }
  for (const path of ['apps/web/src/shared/navigation/index.ts', 'apps/web/src/shared/lib/mock.ts', 'apps/web/src/shared/i18n/messages.ts', 'apps/web/src/entities/system/mock.ts',
    'apps/web/src/features/select-destination/DestinationPicker.tsx',
    'apps/web/src/shared/ui/screen-card/mock.ts', 'apps/web/src/entities/screen-recording/store.ts',
    'apps/web/src/shared/ui/notification/mock.ts', 'apps/web/src/shared/ui/update/mock.ts', 'apps/web/src/shared/ui/system-row/mock.ts', 'apps/web/src/shared/ui/loading/mock.ts', 'apps/web/src/pages/system/ui/GitDetails.tsx', 'apps/intro/src/main.tsx', 'apps/gallery/mount.tsx']) {
    assert.throws(() => checkModule('device', path));
    checkModule('demo', path);
  }
});

test('the drive screen adds its two modules and one font, for the owner page only', () => {
  const files = ['../../vision/out/carrot_vision.wasm', '../../vision/out/carrot_replay.wasm',
    '../../../ui/onroad_native/assets/fonts/PretendardVariable.ttf'];
  for (const path of files) {
    checkModule('device', path);
    for (const mode of ['guest', 'handoff']) assert.throws(() => checkModule(mode, path), path);
  }
  for (const path of ['../../vision/out/other.wasm', '../../vision/crates/web/src/lib.rs', '../../../ui/onroad_native/assets/fonts/other.ttf']) {
    assert.throws(() => checkModule('device', path), path);
  }
});

test('handoff is independent of both web generations and their API clients', () => {
  const entry = 'apps/web/src/handoff/main.tsx';
  checkModule('handoff', entry);
  checkModule('handoff', 'packages/ui/src/Button.tsx');
  for (const mode of ['device', 'guest', 'demo']) assert.throws(() => checkModule(mode, entry));
  for (const path of ['apps/web/src/device/main.tsx', 'apps/web/src/main.tsx', 'packages/protocol/src/api.ts',
    'packages/device-entry/src/discovery.ts', '../web/js/loader.js']) {
    assert.throws(() => checkModule('handoff', path));
  }
});

test('guest entry can share UI but cannot import owner or demo modules', () => {
  for (const path of ['apps/web/src/device/guest.html', 'apps/web/src/device/guest/main.tsx']) {
    checkModule('guest', path);
    assert.throws(() => checkModule('device', path));
    assert.throws(() => checkModule('demo', path));
  }
  checkModule('guest', 'packages/ui/src/Button.tsx');
  for (const path of ['apps/web/src/device/main.tsx', 'apps/web/src/main.tsx', 'packages/device-entry/src/discovery.ts']) {
    assert.throws(() => checkModule('guest', path));
  }
  assert.throws(() => inspectText('guest', 'guest.js', '/api/v1/terminal/stream'));
  assert.throws(() => inspectText('guest', 'guest.js', '/fixtures/data'));
});

test('reject leaked content even in copied assets and omit the value from diagnostics', () => {
  for (const mode of ['device', 'demo']) {
    checkModule(mode, 'packages/ui/src/Button.tsx');
    checkModule(mode, 'apps/web/src/shared/ui/shell/Shell.tsx');
    checkModule(mode, 'apps/web/src/shared/ui/shell-menu/index.ts');
    checkModule(mode, 'apps/web/src/shared/ui/screen-card/ScreenCard.tsx');
    checkModule(mode, 'apps/web/src/shared/ui/notification/NotificationRow.tsx');
    checkModule(mode, 'apps/web/src/shared/lib/notification-copy/index.ts');
    checkModule(mode, 'apps/web/src/shared/navigation/paths.ts');
    checkModule(mode, 'apps/web/src/shared/navigation/routeTransition.ts');
    checkModule(mode, 'apps/web/src/shared/ui/device-info/DeviceInfoDialog.tsx');
    checkModule(mode, 'apps/web/src/shared/ui/update/index.ts');
    checkModule(mode, 'apps/web/src/shared/ui/update/GitDetails.tsx');
    checkModule(mode, 'apps/web/src/shared/ui/update/update.css');
    for (const value of ['https://upload.example.invalid', 'Bearer ' + 'x'.repeat(20), '192.168.9.100']) {
      assert.throws(() => inspectText(mode, 'example.js', value), error => !error.message.includes(value));
    }
  }
  assert.throws(() => inspectText('device', 'index.html', '/fixtures/photos'));
  assert.throws(() => inspectText('demo', 'example.js', '/api/v1/jobs'));
});
