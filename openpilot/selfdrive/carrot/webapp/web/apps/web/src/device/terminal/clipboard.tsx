import { Show, createSignal, onSettled } from 'solid-js';
import { Button, Dialog } from '@carrot/ui';
import type { Locale } from '@/shared/lib/shell-copy';
import { copyField } from '../copy-field';
import { clipboardLabels } from './clipboard-labels';
import './clipboard.css';

export type ClipboardKey = 'copy' | 'paste';
type Session = { selected: () => string; text: () => string; paste: (text: string, run: boolean) => void };

/** The page is plain HTTP, so the browser copies only from a field. Its focus returns afterwards. */
function copyNow(text: string) {
  const field = document.createElement('textarea');
  field.readOnly = true;
  field.className = 'cw-visually-hidden';
  document.body.append(field);
  try { return copyField(field, text); } finally { field.remove(); }
}

function CopyDialog(props: { text: string; locale: Locale; done: () => void; close: () => void }) {
  const t = () => clipboardLabels[props.locale];
  const [manual, setManual] = createSignal(false);
  let field!: HTMLTextAreaElement;
  // The newest lines matter most.
  onSettled(() => { field.scrollTop = field.scrollHeight; });
  function copy() {
    const { selectionStart, selectionEnd, value } = field;
    const part = value.slice(selectionStart, selectionEnd);
    if (part ? copyNow(part) : copyField(field, value)) props.done();
    else setManual(true);
  }
  return (
    <Dialog open title={t().copyTitle} closeLabel={t().close} class="terminal-clipboard" onClose={props.close}
      footer={<Button variant="primary" data-autofocus="" onClick={copy}>{t().copyAll}</Button>}>
      <p class="cw-supporting-text" role={manual() ? 'alert' : undefined}>{manual() ? t().manual : t().copyHint}</p>
      <textarea ref={field} class="terminal-clipboard__text" readonly rows="12" wrap="soft" spellcheck={false}
        aria-label={t().output} value={props.text} />
    </Dialog>
  );
}

function PasteDialog(props: { locale: Locale; send: (text: string, run: boolean) => void; close: () => void }) {
  const t = () => clipboardLabels[props.locale];
  const [text, setText] = createSignal('');
  const send = (run: boolean) => {
    props.send(text().replace(/[\r\n]+$/, ''), run);
    props.close();
  };
  return (
    <Dialog open title={t().pasteTitle} closeLabel={t().close} class="terminal-clipboard" onClose={props.close}
      footer={<>
        <Button variant="secondary" disabled={!text().trim()} onClick={() => send(false)}>{t().insert}</Button>
        <Button variant="primary" disabled={!text().trim()} onClick={() => send(true)}>{t().run}</Button>
      </>}>
      <p class="cw-supporting-text">{t().pasteHint}</p>
      <textarea class="terminal-clipboard__text" data-autofocus="" rows="4" spellcheck={false} autocapitalize="off" autocomplete="off"
        aria-label={t().command} value={text()} onInput={event => setText(event.currentTarget.value)} />
    </Dialog>
  );
}

/** Copy and paste by touch, where the terminal itself has neither a selection nor a menu. */
export function createClipboard(session: () => Session | undefined, notice: (text: string) => void, locale: () => Locale) {
  const [open, setOpen] = createSignal<{ kind: ClipboardKey; text: string }>();
  const t = () => clipboardLabels[locale()];
  const close = () => setOpen(undefined);
  const copied = () => { close(); notice(t().copied); };
  return {
    press(kind: ClipboardKey) {
      const selected = kind === 'copy' && session()?.selected();
      if (selected && copyNow(selected)) copied();
      else setOpen({ kind, text: kind === 'copy' ? session()?.text() ?? '' : '' });
    },
    View: () => (
      <Show when={open()}>{active =>
        <Show when={active().kind === 'copy'} fallback={
          <PasteDialog locale={locale()} send={(text, run) => session()?.paste(text, run)} close={close} />
        }>
          <CopyDialog text={active().text} locale={locale()} done={copied} close={close} />
        </Show>
      }</Show>
    ),
  };
}
