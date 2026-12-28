import { For, Show, createEffect, createSignal, createUniqueId } from 'solid-js';
import { Button } from './Button';
import { IconCheck, IconChevronDown, IconMoreVertical } from './icons';
import { watchPopup } from './popupEvents';

export interface ActionMenuItem {
  label: string;
  /** Short state beside the label, such as why the command is unavailable. */
  detail?: string;
  /** A checkable setting can be switched without closing the menu. */
  keepOpen?: boolean;
  onSelect: () => void;
  tone?: 'default' | 'danger';
  checked?: boolean;
  disabled?: boolean;
  separatorBefore?: boolean;
}

export interface ActionMenuProps {
  label: string;
  triggerText?: string;
  menuLabel: string;
  items: readonly ActionMenuItem[];
  class?: string;
  triggerClass?: string;
}

/** Keyboard-navigable commands for a row, preview or dialog. Only open panels mount. */
export function ActionMenu(props: ActionMenuProps) {
  const menuId = createUniqueId();
  const [open, setOpen] = createSignal(false);
  let anchorRef: HTMLDivElement | undefined;
  let menuRef: HTMLDivElement | undefined;
  let anchorRect: DOMRect | undefined;
  let initialFocus: 'first' | 'last' = 'first';

  const trigger = () => anchorRef?.querySelector<HTMLButtonElement>('.cw-action-menu__trigger');
  const menuItems = () => [
    ...(menuRef?.querySelectorAll<HTMLButtonElement>('.cw-action-menu__item') ?? []),
  ];

  const focusItem = (item: HTMLButtonElement | undefined) => {
    if (!item || !menuRef) return;
    item.focus({ preventScroll: true });
    // Scrolling the focused option must not move the player or the page.
    const bottom = item.offsetTop + item.offsetHeight;
    if (item.offsetTop < menuRef.scrollTop) menuRef.scrollTop = item.offsetTop;
    else if (bottom > menuRef.scrollTop + menuRef.clientHeight) {
      menuRef.scrollTop = bottom - menuRef.clientHeight;
    }
  };

  const focusMenuItem = (which: 'first' | 'last') => {
    const items = menuItems();
    focusItem(which === 'last' ? items[items.length - 1] : items[0]);
    if (menuRef) menuRef.scrollTop = which === 'last' ? menuRef.scrollHeight : 0;
  };

  const focusTrigger = () => {
    trigger()?.focus({ preventScroll: true });
  };

  const close = (restoreFocus = false) => {
    setOpen(false);
    if (restoreFocus) queueMicrotask(focusTrigger);
  };

  const placeMenu = (button: HTMLButtonElement, menu: HTMLDivElement) => {
    anchorRect = button.getBoundingClientRect();
    const style = getComputedStyle(menu);
    const px = (token: string) => Number.parseFloat(style.getPropertyValue(token)) || 0;
    const margin = px('--cw-space-2');
    const gap = px('--cw-dropdown-menu-offset');
    // Without popovers, a transformed dialog clips descendants. Use the
    // scrollable body's bounds and position relative to the menu wrapper.
    const local = style.position === 'absolute';
    const bounds = local ? menu.closest('.cw-dialog__body, dialog')?.getBoundingClientRect() : undefined;
    const origin = local ? anchorRef?.getBoundingClientRect() : undefined;
    const start = (bounds?.left ?? 0) + margin;
    const end = (bounds?.right ?? document.documentElement.clientWidth) - margin;
    const top = (bounds?.top ?? 0) + margin;
    const bottom = (bounds?.bottom ?? window.innerHeight) - margin;
    menu.style.maxWidth = `${Math.max(0, end - start)}px`;

    // Measure the unscaled panel. A long menu scrolls without moving its row.
    const { offsetWidth: width, offsetHeight: height } = menu;
    const above = anchorRect.top - top - gap;
    const below = bottom - anchorRect.bottom - gap;
    const flip = below < height && above > below;
    const available = Math.max(above, below, px('--cw-dropdown-item-height'));
    const panelHeight = Math.min(height, available, bottom - top);
    if (panelHeight < height) menu.style.maxHeight = `${panelHeight}px`;
    const left = Math.max(start, Math.min(anchorRect.right - width, end - width));
    const y = flip ? anchorRect.top - gap - panelHeight : anchorRect.bottom + gap;
    menu.style.left = `${Math.round(left - (origin?.left ?? 0))}px`;
    menu.style.top = `${Math.round(Math.max(top, Math.min(y, bottom - panelHeight)) - (origin?.top ?? 0))}px`;
    menu.dataset.placement = flip ? 'top' : 'bottom';
    menu.dataset.positioned = 'true';
  };

  const onTriggerKeyDown = (event: KeyboardEvent) => {
    if (event.defaultPrevented || event.isComposing || event.altKey || event.ctrlKey || event.metaKey) return;
    if (event.target !== trigger()) return;
    if (event.key !== 'ArrowDown' && event.key !== 'ArrowUp') return;
    event.preventDefault();
    initialFocus = event.key === 'ArrowUp' ? 'last' : 'first';
    if (open()) focusMenuItem(initialFocus);
    else setOpen(true);
  };

  const onViewportChange = (event: Event) => {
    if (!open()) return;
    // A scroll queued before the click can be delivered after the menu opens.
    if (event.type === 'scroll') {
      const current = trigger()?.getBoundingClientRect();
      if (current && current.left === anchorRect?.left && current.top === anchorRect.top) return;
    }
    close(menuRef?.contains(document.activeElement));
  };

  createEffect(
    () => open(),
    (isOpen) => {
      if (!isOpen) return;
      const button = trigger();
      const menu = menuRef;
      if (!button || !menu) return;
      // The top layer avoids clipping by scrollable rows and transformed dialogs.
      if (typeof menu.showPopover === 'function') {
        menu.popover = 'manual';
        try {
          menu.showPopover();
        } catch {
          menu.removeAttribute('popover');
        }
      }
      placeMenu(button, menu);
      queueMicrotask(() => {
        if (open() && menu.isConnected) focusMenuItem(initialFocus);
      });
      const unwatch = watchPopup(menu, close, onViewportChange);
      return () => {
        unwatch();
        if (menu.isConnected && menu.hasAttribute('popover') && menu.matches(':popover-open')) {
          menu.hidePopover();
        }
      };
    },
  );

  const toggle = () => {
    if (open()) {
      close(false);
    } else {
      initialFocus = 'first';
      setOpen(true);
    }
  };

  const select = (item: ActionMenuItem) => {
    // Keep disabled commands in arrow-key navigation so their state is discoverable.
    if (item.disabled) return;
    if (!item.keepOpen) {
      setOpen(false);
      focusTrigger();
    }
    item.onSelect();
  };

  const onMenuKeyDown = (event: KeyboardEvent) => {
    if (event.defaultPrevented || event.isComposing || event.altKey || event.ctrlKey || event.metaKey) return;
    const items = menuItems();
    if (items.length === 0) return;
    const current = items.indexOf(document.activeElement as HTMLButtonElement);
    if (event.key === 'ArrowDown') {
      event.preventDefault();
      focusItem(items[(current + 1 + items.length) % items.length]);
    } else if (event.key === 'ArrowUp') {
      event.preventDefault();
      focusItem(items[(current - 1 + items.length) % items.length]);
    } else if (event.key === 'Home') {
      event.preventDefault();
      focusMenuItem('first');
    } else if (event.key === 'End') {
      event.preventDefault();
      focusMenuItem('last');
    } else if (event.key === 'Escape') {
      event.preventDefault();
      event.stopPropagation();
      close(true);
    } else if (event.key === 'Tab') {
      // Start native Tab / Shift+Tab traversal at the persistent trigger.
      focusTrigger();
      close();
    }
  };

  return (
    <div
      class={`cw-action-menu${props.triggerText ? ' cw-action-menu--text' : ''}${props.class ? ` ${props.class}` : ''}`}
      ref={anchorRef}
      onKeyDown={onTriggerKeyDown}
    >
      <Button
        variant="secondary"
        size="sm"
        class={`cw-action-menu__trigger${props.triggerClass ? ` ${props.triggerClass}` : ''}`}
        aria-label={props.label}
        disabled={props.items.length === 0}
        title={props.label}
        aria-haspopup="menu"
        aria-expanded={open()}
        aria-controls={open() ? menuId : undefined}
        onClick={toggle}
      >
        <Show when={props.triggerText} fallback={<IconMoreVertical class="cw-icon--sm" />}>
          <span>{props.triggerText}</span>
          <IconChevronDown class="cw-icon--sm" />
        </Show>
      </Button>
      <Show when={open()}>
        <div
          ref={menuRef}
          id={menuId}
          class="cw-action-menu__panel"
          role="menu"
          aria-label={props.menuLabel}
          onKeyDown={onMenuKeyDown}
        >
          <For each={props.items}>
            {(item, index) => (
              <>
                <Show when={item.separatorBefore && index() > 0}>
                  <div class="cw-action-menu__separator" role="separator" />
                </Show>
                <button
                  type="button"
                  role={item.checked === undefined ? 'menuitem' : 'menuitemcheckbox'}
                  aria-checked={item.checked === undefined ? undefined : item.checked ? 'true' : 'false'}
                  aria-disabled={item.disabled ? 'true' : undefined}
                  tabindex="-1"
                  class="cw-action-menu__item"
                  data-tone={item.tone ?? 'default'}
                  onClick={() => select(item)}
                >
                  {item.label}
                  <Show when={item.detail}>
                    <span class="cw-action-menu__detail">{item.detail}</span>
                  </Show>
                  <Show when={item.checked !== undefined}>
                    <IconCheck class="cw-action-menu__check" />
                  </Show>
                </button>
              </>
            )}
          </For>
        </div>
      </Show>
    </div>
  );
}

export const actionMenuMeta = {
  name: 'ActionMenu',
  status: 'alpha',
  summary: '더보기 버튼이나 이름이 있는 버튼으로 명령 목록을 엽니다.',
  tokens: ['size.touch', 'dropdown.menu.*', 'dropdown.item.*', 'dropdown.separator.*', 'dropdown.check.*'],
} as const;
