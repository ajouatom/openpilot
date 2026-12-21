import type { ApiError, Capabilities, Health, paths } from '@carrot/protocol';
import { protocolVersion } from '@carrot/protocol';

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
