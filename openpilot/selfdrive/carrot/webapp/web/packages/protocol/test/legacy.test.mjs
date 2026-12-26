// Test-only comparison with the previous clients. No live requests or old API routes.
import assert from 'node:assert/strict';
import test from 'node:test';
import cases from '../../../../schemas/fixtures/legacy-http.json' with { type: 'json' };
import { partial } from './consumer.ts';

function legacyOutcome(status, response) {
  const { ok, error_code, applied, failed, preview, result, ...fields } = response;
  if (result?.fail_cnt) {
    const failedKeys = result.fails.map(fail => fail.key);
    const incomplete = new Set(failedKeys).size !== result.fail_cnt;
    const saved = incomplete ? [] : preview.entries
      .filter(entry => entry.apply && !failedKeys.includes(entry.key)).map(entry => entry.key);
    return {
      code: 'PARTIAL_FAILURE',
      result: { applied: saved, failed: failedKeys, incomplete },
    };
  }
  if (failed && Object.keys(failed).length) {
    return {
      code: 'PARTIAL_FAILURE',
      result: { applied: Object.keys(applied), failed: Object.keys(failed), incomplete: false },
    };
  }
  if (status < 200 || status >= 300 || ok === false) {
    return { code: error_code ?? ({ 400: 'INVALID_REQUEST', 403: 'FORBIDDEN', 404: 'NOT_FOUND' })[status] };
  }
  return fields;
}

test('legacy HTTP status, explicit failure and partial writes retain their meaning', () => {
  for (const { method, path, status, response, expected } of cases) {
    const outcome = legacyOutcome(status, response);
    assert.deepEqual(outcome, expected, method + ' ' + path);
    if (outcome.result) assert.deepEqual(outcome.result, partial.result);
  }
  const failure = { error_code: 'UNKNOWN_TOOL_ACTION' };
  assert.equal(legacyOutcome(200, { ok: false, ...failure }).code, failure.error_code);
  assert.equal(legacyOutcome(400, { ok: true, ...failure }).code, failure.error_code);
});

test('a truncated profile failure list cannot prove which remaining keys were saved', () => {
  const keys = Array.from({ length: 32 }, (_, i) => ({ key: String(i), apply: true }));
  const fails = keys.slice(0, 30).map(({ key }) => ({ key }));
  const { result } = legacyOutcome(200, {
    ok: true, preview: { entries: keys }, result: { ok_cnt: 1, fail_cnt: 31, fails },
  });
  assert.deepEqual(result, { incomplete: true, applied: [], failed: fails.map(f => f.key) });
});
