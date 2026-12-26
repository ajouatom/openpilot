import assert from 'node:assert/strict';

export async function checkAccessibility(page) {
  const issues = await page.evaluate(async () => {
    // Inspect the settled foreground/background pair after pending controls
    // re-enable. Ignore looping animations such as a spinner.
    await document.fonts.ready;
    // A transition in a content-visibility:auto row can finish offscreen
    // without resolving its finished promise. Sample its actual play state.
    const transitions = document.getAnimations().filter(a => Number.isFinite(a.effect?.getComputedTiming().endTime));
    while (transitions.some(a => a.playState === 'running')) {
      await new Promise(resolve => requestAnimationFrame(resolve));
    }
    return (await window.axe.run()).violations.map(({ id, nodes }) =>
      ({ id, nodes: nodes.map(({ target, failureSummary }) => ({ target, failureSummary })) }));
  });
  assert.deepEqual(issues, []);
}
