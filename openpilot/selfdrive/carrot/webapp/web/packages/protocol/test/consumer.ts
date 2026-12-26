import type { ApiError, Capabilities, GitChange, Health, Job, paths } from '@carrot/protocol';
import { apiJson, guidePageBlob, protocolVersion } from '@carrot/protocol';
import { apiBlob } from '../src/http.ts';

type Responses = paths['/api/v1/capabilities']['get']['responses'];
export const health = { server_build_id: 'test' } satisfies Health;
export const capabilities = {
  ...health,
  protocol_version: protocolVersion,
  supported_features: ['health', 'capabilities'],
} satisfies Capabilities & Responses[200]['content']['application/json'];

export const partial = {
  type: 'about:blank',
  title: 'Internal Server Error',
  status: 500,
  code: 'PARTIAL_FAILURE',
  request_id: '23',
  result: { applied: ['Saved'], failed: ['Failed'], incomplete: false },
} satisfies ApiError & Responses['default']['content']['application/problem+json'];

// @ts-expect-error A partial result must distinguish a truncated failure list.
const incomplete: ApiError = { ...partial, result: { applied: [], failed: [] } };
// @ts-expect-error Free-form server text is not a machine error code.
const badCode: ApiError = { ...partial, code: 'arbitrary exception' };

type Image = paths['/api/v1/device/guide/{page}']['get']['responses'][200]['content']['image/png'];
export function guide(image: Image): Blob { return image; }

function checkRequests(body: GitChange) {
  const path = { job_id: 'job-1' };
  const current: Promise<Job> = apiJson('get', '/api/v1/jobs/{job_id}', { path });
  const cancelling: Promise<Job> = apiJson('post', '/api/v1/jobs/{job_id}/cancel', { path, expectedStatus: 202 });
  const cleared: Promise<void> = apiJson('delete', '/api/v1/jobs/finished', { expectedStatus: 204 });
  // @ts-expect-error Clearing history has no JSON response.
  apiJson('delete', '/api/v1/jobs/finished', {});
  // @ts-expect-error The active collection cannot be deleted.
  apiJson('delete', '/api/v1/jobs', { expectedStatus: 204 });
  // @ts-expect-error A cancellation request requires an acceptance receipt.
  apiJson('post', '/api/v1/jobs/{job_id}/cancel', { path, expectedStatus: 204 });
  const accepted: Promise<Job> = apiJson('post', '/api/v1/system/update/jobs', { body, expectedStatus: 202 });
  // @ts-expect-error The caller must opt in to a receipt, not a completion result.
  apiJson('post', '/api/v1/system/update/jobs', { body });
  // @ts-expect-error Synchronous changes require the observed result.
  apiJson('post', '/api/v1/system/update/apply', { body, expectedStatus: 202 });
  // @ts-expect-error Binary endpoints cannot be read as JSON.
  apiJson('get', '/api/v1/device/guide/{page}', { path: { page: 1 } });
  // @ts-expect-error A 204 preview alternative does not make the PNG a JSON operation.
  apiJson('get', '/api/v1/navigation/map.png', { expectedStatus: 204 });
  // @ts-expect-error A clear must explicitly send null.
  apiJson('patch', '/api/v1/navigation/destination', { body: { expected: 'old' } });
  const page: Promise<Image> = guidePageBlob(1, new AbortController().signal);
  // @ts-expect-error JSON endpoints cannot be read as files.
  apiBlob('/api/v1/capabilities', {});
  // @ts-expect-error A guide request needs a numeric page.
  apiBlob('/api/v1/device/guide/{page}', { path: { page: '1' } });
  // @ts-expect-error Profile lookup needs an ID.
  apiJson('get', '/api/v1/settings/profiles/{id}', {});
  // @ts-expect-error The settings value endpoint does not accept POST.
  apiJson('post', '/api/v1/settings/value', {});
  // @ts-expect-error A write requires the corresponding request body.
  apiJson('patch', '/api/v1/settings/value', {});
  // @ts-expect-error The reconciliation flag is a boolean.
  apiJson('get', '/api/v1/system/update', { query: { after_change: 'true' } });
  apiJson('patch', '/api/v1/system/update/policy', { body: { auto_update_reboot: { expected: 'off', value: 'park' } } });
  // @ts-expect-error A stale whole-policy replacement is no longer accepted.
  apiJson('patch', '/api/v1/system/update/policy', { body: { auto_update_git_pull: false, auto_update_reboot: 'off' } });
  apiJson('delete', '/api/v1/web-settings/upload', { expectedStatus: 204 });
}
