const maxAgeMs = 300_000;
let changes = 0;

/** Everything read until now may be outdated. */
export function forget() {
  changes++;
}

/**
 * The last reading of one kind in this tab. A page shows it at once and still reads again.
 * Any request that can change the device forgets it.
 */
export function createMemory<T>() {
  let kept: { value: T; mark: number; time: number } | undefined;
  return {
    /** Take this before the read. A change during the read makes its answer worthless. */
    mark: () => changes,
    keep(value: T, mark: number) {
      kept = { value, mark, time: performance.now() };
      return value;
    },
    recall: () => kept?.mark === changes && performance.now() - kept.time < maxAgeMs ? kept.value : undefined,
  };
}
