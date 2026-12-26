// Marks, joiners and conjoining jamo. The shell erases them together with the letter before them.
const attached = /[\p{Mn}\p{Me}\u200b-\u200d\ufe00-\ufe0f\u1160-\u11ff]/u;

/** How to turn the text before an edit into the text after it. The edit ended at the caret. */
export function keystrokes(before: string, after: string, caret: number) {
  const rest = after.slice(caret);
  const kept = before.endsWith(rest) ? rest.length : 0;
  const old = [...before.slice(0, before.length - kept)];
  const next = [...after.slice(0, after.length - kept)];
  let same = 0;
  while (same < old.length && old[same] === next[same]) same++;
  while (same > 0 && same < old.length && attached.test(old[same]!)) same--;
  const removed = old.slice(same);
  return {
    erase: removed.length && Math.max(1, removed.filter(char => !attached.test(char)).length),
    insert: next.slice(same).join(''),
  };
}
