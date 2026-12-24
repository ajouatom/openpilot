import { HttpError, validApplyResult, type ApplyResult } from '@carrot/protocol';

// A confirmed write can outlive its view. Both operations stage and verify many Params.
export const batchRequest = { timeoutMs: 30_000 };
export type TrackBatch = (request: Promise<ApplyResult>, view?: AbortSignal) => void;

export async function batchResult(request: Promise<ApplyResult>, keys: string[], allowSubset = false) {
  let result: ApplyResult;
  try {
    result = await request;
  } catch (error) {
    if (!(error instanceof HttpError && error.status === 500 && error.problem?.code === 'PARTIAL_FAILURE'
      && error.problem.result)) throw error;
    result = error.problem.result;
  }
  if (!validApplyResult(result, keys, allowSubset)) throw new Error('Invalid settings receipt');
  return result;
}
