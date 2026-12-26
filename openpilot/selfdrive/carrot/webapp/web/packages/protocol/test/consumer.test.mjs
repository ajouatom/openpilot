import assert from 'node:assert/strict';
import test from 'node:test';
import { supportsFeature } from '@carrot/protocol';
import { capabilities, health } from './consumer.ts';

test('accept additive changes, reject malformed or incompatible feature lists', () => {
  const supportsHealth = value => supportsFeature(value, 'health');
  assert.ok(supportsHealth({ ...capabilities, extra: 1, supported_features: ['future', 'health'] }));
  for (const value of [
    undefined, null, health, { ...capabilities, protocol_version: capabilities.protocol_version + 1 },
    { ...capabilities, server_build_id: ' ' }, { ...capabilities, supported_features: ['future'] },
    { ...capabilities, supported_features: ['health', 0] }, { ...capabilities, supported_features: 'health' },
  ]) assert.equal(supportsHealth(value), false);
});
