import { apiJson, HttpError, validApplyResult, type ApplyResult, type IntroSetup, type IntroState } from '@carrot/protocol';
import { readIntro } from '@carrot/device-entry/intro';

type Receipt = {
  status: 'saved' | 'failed' | 'conflict' | 'partial' | 'unknown';
  state?: IntroState;
  result?: ApplyResult;
};

const reason = { new: 'user_finished', restore: 'restored_file', skip: 'skipped' };

export async function applyIntro(expectedRevision: string, setup: IntroSetup): Promise<Receipt> {
  const keys = setup.kind === 'restore' ? setup.backup.keys : setup.kind === 'skip' ? [] : undefined;
  let result: ApplyResult;
  try {
    result = await apiJson('post', '/api/v1/intro/complete', {
      body: { expected_revision: expectedRevision, setup }, timeoutMs: 30000,
    });
  } catch (error) {
    if (error instanceof HttpError) {
      if (error.status === 409) return { status: 'conflict' };
      if (error.problem?.code === 'PARTIAL_FAILURE' && validApplyResult(error.problem.result, keys))
        return { status: 'partial', result: error.problem.result };
      if (error.status && error.status >= 400 && error.status < 500) return { status: 'failed' };
    }
    return { status: 'unknown' };
  }
  if (!validApplyResult(result, keys)) return { status: 'unknown' };
  if (result.incomplete || result.failed.length) return { status: 'partial', result };
  if (setup.kind === 'new' && !result.applied.includes('CarSelected3')) return { status: 'unknown' };
  // Never repeat a write when the completion marker could not be confirmed.
  const state = await readIntro().catch(() => undefined);
  if (!state?.completed || state.should_show || state.reason !== reason[setup.kind])
    return { status: 'unknown', result };
  return { status: 'saved', result, state };
}
