/** Older gallery examples use the full demo trace. Normal log links always open their recorded duration. */
export function replayPath(segmentId: string, demo = false) {
  const path = '/logs/replay/' + encodeURIComponent(segmentId);
  return demo ? path + '?demo=1' : path;
}
