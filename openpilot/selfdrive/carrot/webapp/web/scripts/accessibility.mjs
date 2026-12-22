import assert from 'node:assert/strict';

export async function checkAccessibility(page) {
  const issues = await page.evaluate(async () => {
    // Inspect the settled foreground/background pair after pending controls
    // re-enable. Ignore looping animations such as a spinner.
    await document.fonts.ready;
    await Promise.allSettled(document.getAnimations()
      .filter(a => Number.isFinite(a.effect?.getComputedTiming().endTime)).map(a => a.finished));
    return (await window.axe.run()).violations.map(({ id, nodes }) =>
      ({ id, nodes: nodes.map(({ target, failureSummary }) => ({ target, failureSummary })) }));
  });
  assert.deepEqual(issues, []);
}
