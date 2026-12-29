import assert from 'node:assert/strict';

/** Pairs of framed buttons with no room between them, as when the styles of their row are missing. */
function touchingButtons() {
  // A list that scrolls hides buttons under its edges.
  const shown = el => {
    let { left, right, top, bottom } = el.getBoundingClientRect();
    for (let up = el.parentElement; up; up = up.parentElement) {
      if (getComputedStyle(up).overflow === 'visible') continue;
      const edge = up.getBoundingClientRect();
      left = Math.max(left, edge.left); right = Math.min(right, edge.right);
      top = Math.max(top, edge.top); bottom = Math.min(bottom, edge.bottom);
    }
    return { left, right, top, bottom };
  };
  const buttons = [...document.querySelectorAll('.cw-btn:not(.cw-btn--ghost)')]
    .filter(el => el.checkVisibility({ visibilityProperty: true, opacityProperty: true }))
    .map(el => ({ el, box: shown(el), layer: el.closest('dialog') }))
    .filter(({ box }) => box.right > box.left && box.bottom > box.top);
  const least = 4;
  return buttons.flatMap(({ el, box: a, layer }, i) => buttons.slice(i + 1)
    .filter(({ box: b, layer: other }) => layer === other
      && Math.max(a.left, b.left) - Math.min(a.right, b.right) < least
      && Math.max(a.top, b.top) - Math.min(a.bottom, b.bottom) < least)
    .map(other => [el, other.el].map(button => button.textContent.trim() || button.className).join(' | ')));
}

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
  assert.deepEqual(await page.evaluate(touchingButtons), [], 'buttons touch each other');
}
