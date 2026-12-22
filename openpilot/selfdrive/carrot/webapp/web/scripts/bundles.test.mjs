import assert from 'node:assert/strict';
import test from 'node:test';
import { bundleGuard, checkModule } from './bundle-guard.mjs';
import { inspectText } from './outputs.mjs';

test('only the device entry can import the protocol, only demos can import fixtures', () => {
  assert.throws(() => bundleGuard('production'));
  for (const path of ['packages/device-entry/src/discovery.ts', 'packages/protocol/src/preferences.ts', 'apps/web/src/device/main.tsx']) {
    assert.throws(() => checkModule('demo', path));
    checkModule('device', path);
  }
  for (const path of ['apps/web/src/shared/navigation/index.ts', 'apps/web/src/shared/lib/mock.ts', 'apps/web/src/shared/i18n/messages.ts', 'apps/web/src/entities/system/mock.ts',
    'apps/web/src/shared/ui/screen-card/mock.ts', 'apps/web/src/entities/screen-recording/store.ts',
    'apps/web/src/shared/ui/notification/mock.ts', 'apps/web/src/shared/ui/update/mock.ts', 'apps/web/src/pages/system/ui/GitDetails.tsx', 'apps/intro/src/main.tsx', 'apps/gallery/mount.tsx']) {
    assert.throws(() => checkModule('device', path));
    checkModule('demo', path);
  }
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
