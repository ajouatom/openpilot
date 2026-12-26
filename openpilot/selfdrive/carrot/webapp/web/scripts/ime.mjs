/** Write one word the way an input method does: a few drafts, then the text. */
export async function typeComposed(cdp, drafts, text) {
  for (const draft of drafts) {
    await cdp.send('Input.imeSetComposition', { text: draft, selectionStart: draft.length, selectionEnd: draft.length });
  }
  await cdp.send('Input.insertText', { text });
}
