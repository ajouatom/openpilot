import assert from 'node:assert/strict';
import test from 'node:test';
import { keystrokes } from '../apps/web/src/device/terminal/keystrokes.ts';

/** What a shell shows after the keys. It erases a letter together with its marks. */
function shell(line, { erase, insert }) {
  let text = line;
  for (let i = 0; i < erase; i++) text = text.replace(/[^\p{Mn}\u200d\ufe0f\u1160-\u11ff][\p{Mn}\u200d\ufe0f\u1160-\u11ff]*$/u, '');
  return text + insert;
}

test('every step of a composition leaves the shell with the text on screen', () => {
  for (const steps of [
    ['ㅎ', '하', '한', '한ㄱ', '한그', '한글', '한그', '한ㄱ', '한'],
    ['ls ㄷ', 'ls 다', 'ls 달', 'ls 닭', 'ls 달가', 'ls 달가 '],
    ['n', 'ni', 'nih', 'niha', '你好', '你好,', '你好'],
    ['k', 'か', 'かn', 'かん', 'かんj', 'かんじ', '漢字', '感じ'],
    ['t', 'to', 'tô', 'tôi', 'tối'],
    ['e', 'é', 'éc', 'e'],
    ['นํ', 'นํ้', 'น้ำ'],
    ['namaste', 'नमस्ते', 'नमस्त', 'नमस्'],
    ['\u1112', '\u1112\u1161', '\u1112\u1161\u11ab', '\u1112\u1161\u1102\u1161'],
    ['👍', '👍🏽', '👨‍👩‍👧', ''],
    ['lo', 'hello', 'hello world'],
  ]) {
    let line = '';
    let before = '';
    for (const after of steps) {
      line = shell(line, keystrokes(before, after, after.length));
      assert.equal(line, after, steps.join(' → '));
      before = after;
    }
  }
});

test('an edit inside the line only sends the edit', () => {
  assert.deepEqual(keystrokes('한글', '한국글', 2), { erase: 0, insert: '국' });
  assert.deepEqual(keystrokes('ㅎ abc', '하 abc', 1), { erase: 1, insert: '하' });
  assert.deepEqual(keystrokes('한국글', '한글', 1), { erase: 1, insert: '' });
  assert.deepEqual(keystrokes('한글', '한글', 1), { erase: 0, insert: '' });
});
