import { createEffect } from 'solid-js';
import type { Locale } from '@/shared/lib/shell-copy';
import { openAssistantDialog } from '../../../../../../../web/src/features/tools/assistant.js';
import './styles.css';

/** The installed web's assistant panel, in this page instead of a dialog. */
export function AssistantView(props: { locale: Locale }) {
  let page!: HTMLDivElement;
  function show() {
    Object.assign(globalThis, {
      appAlert: (_text: string, { messageHtml }: { messageHtml: string }) => { page.innerHTML = messageHtml; },
    });
    openAssistantDialog();
    for (const button of page.querySelectorAll('.btn')) button.classList.add('cw-btn', 'cw-btn--secondary');
    // Disconnecting also takes the permissions back. The buttons below only learn that when they are made again.
    const button = page.querySelector<HTMLButtonElement>('#assistantDisconnect')!;
    const disconnect = button.onclick as () => Promise<void>;
    button.onclick = () => void disconnect().then(show);
  }
  createEffect(() => props.locale, show);
  return <div ref={page} />;
}
