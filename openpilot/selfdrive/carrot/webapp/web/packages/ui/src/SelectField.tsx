import { For, Show, createEffect, createMemo, createSignal, createUniqueId, onCleanup } from 'solid-js';
import { IconCheck, IconChevronDown } from './icons';
import { watchPopup } from './popupEvents';

export interface SelectOption {
  value: string;
  label: string;
  disabled?: boolean;
}

export interface SelectFieldProps {
  value: string;
  options: readonly SelectOption[];
  onChange: (value: string) => void;
  label: string;
  /** Compact summary on the trigger. List items always retain the full label. */
  triggerLabel?: string;
  disabled?: boolean;
  class?: string;
}

/** Without the top layer (Safari before 17), a dialog clips and shifts a custom list. */
const topLayer = typeof HTMLElement === 'undefined' || 'showPopover' in HTMLElement.prototype;

/** Tokenized select. Opens its own list in the top layer, or the browser's where there is none. */
export function SelectField(props: SelectFieldProps) {
  return topLayer ? <ListSelect {...props} /> : <NativeSelect {...props} />;
}

function NativeSelect(props: SelectFieldProps) {
  return (
    <span class={`cw-select-wrap${props.class ? ` ${props.class}` : ''}`}>
      <select
        class="cw-select cw-select--native"
        aria-label={props.label}
        data-value={props.value}
        disabled={props.disabled}
        onChange={(event) => {
          const { value } = event.currentTarget;
          // The owner decides. Show its value until it accepts the choice.
          event.currentTarget.value = props.value;
          if (value !== props.value) props.onChange(value);
        }}
      >
        <For each={props.options}>
          {(option) => <option value={option.value} selected={option.value === props.value} disabled={option.disabled}>{option.label}</option>}
        </For>
      </select>
      <IconChevronDown class="cw-select__chevron" />
    </span>
  );
}

function ListSelect(props: SelectFieldProps) {
  const listboxId = createUniqueId();
  let triggerRef: HTMLButtonElement | undefined;
  let menuRef: HTMLDivElement | undefined;

  const [open, setOpen] = createSignal(false);
  const [activeIndex, setActiveIndex] = createSignal(0);
  const optionId = (index: number) => `${listboxId}-option-${index}`;

  const selectedIndex = createMemo(() => {
    const idx = props.options.findIndex((opt) => opt.value === props.value);
    return idx >= 0 ? idx : 0;
  });

  const selectedLabel = createMemo(() => props.options[selectedIndex()]?.label ?? '');

  const computePosition = () => {
    if (!triggerRef || !menuRef) return;
    const rect = triggerRef.getBoundingClientRect();
    const style = getComputedStyle(menuRef);
    const px = (token: string) => Number.parseFloat(style.getPropertyValue(token)) || 0;
    const margin = px('--cw-space-2');
    const gap = px('--cw-dropdown-menu-offset');
    const viewportWidth = document.documentElement.clientWidth;
    const spaceBelow = window.innerHeight - rect.bottom - margin - gap;
    const spaceAbove = rect.top - margin - gap;

    // Measure the open, unscaled list, including its check column and scrollbar.
    const limit = Math.max(0, viewportWidth - 2 * margin);
    menuRef.style.setProperty('--_select-anchor', `${Math.min(rect.width, limit)}px`);
    menuRef.style.maxWidth = `${limit}px`;
    menuRef.style.setProperty('--_select-available', `${Math.max(0, spaceAbove, spaceBelow)}px`);
    const { offsetWidth: width, offsetHeight: height } = menuRef;
    const above = spaceBelow < height && spaceAbove > spaceBelow;
    const top = above ? Math.max(margin, rect.top - gap) : Math.min(window.innerHeight - margin, rect.bottom + gap);
    menuRef.dataset.placement = above ? 'top' : 'bottom';
    menuRef.style.top = `${top}px`;
    menuRef.style.left = `${Math.max(margin, Math.min(rect.right - width, viewportWidth - width - margin))}px`;
  };

  const closeMenu = (restoreFocus = false) => {
    if (!open()) return;
    setOpen(false);
    try {
      if (menuRef?.matches(':popover-open')) menuRef.hidePopover();
    } catch {
      // Fallback for environments without Popover API
    }
    if (restoreFocus) triggerRef?.focus();
  };

  const openMenu = () => {
    if (props.disabled || !props.options.length) return;
    // WebKit can activate a button without focusing it. Escape and arrow
    // keys must reach the combobox before its containing dialog.
    triggerRef?.focus({ preventScroll: true });
    setActiveIndex(selectedIndex());
    setOpen(true);
    try {
      if (menuRef && !menuRef.matches(':popover-open')) menuRef.showPopover();
    } catch {
      // Fallback for environments without Popover API
    }
  };

  const toggleMenu = () => {
    if (open()) closeMenu(false);
    else openMenu();
  };

  // Keep DOM focus on the combobox. Scroll only the list, never its containing dialog.
  const revealActive = () => {
    const item = menuRef?.children[activeIndex()] as HTMLElement | undefined;
    if (!menuRef || !item) return;
    if (item.offsetTop < menuRef.scrollTop) menuRef.scrollTop = item.offsetTop;
    else if (item.offsetTop + item.offsetHeight > menuRef.scrollTop + menuRef.clientHeight) {
      menuRef.scrollTop = item.offsetTop + item.offsetHeight - menuRef.clientHeight;
    }
  };

  const commit = ({ value, disabled }: SelectOption) => {
    if (disabled) return;
    if (value !== props.value) props.onChange(value);
    closeMenu(true);
  };

  onCleanup(() => {
    closeMenu(false);
  });

  createEffect(
    () => open(),
    (isOpen) => {
      if (!isOpen || !menuRef || !triggerRef) return;
      computePosition();
      let frame: number | undefined;
      const reposition = () => {
        if (frame !== undefined) return;
        frame = window.requestAnimationFrame(() => {
          frame = undefined;
          if (!open()) return;
          computePosition();
          revealActive();
        });
      };
      const unwatch = watchPopup(menuRef, closeMenu, reposition);
      const observer = new ResizeObserver(reposition);
      observer.observe(menuRef);
      observer.observe(triggerRef);
      return () => {
        observer.disconnect();
        if (frame !== undefined) window.cancelAnimationFrame(frame);
        unwatch();
      };
    },
  );

  createEffect(
    () => open() ? [activeIndex(), props.options.length, props.disabled] as const : undefined,
    (active) => {
      if (!active) return;
      const [index, count, disabled] = active;
      if (!count || disabled) return closeMenu();
      if (index >= count) return void setActiveIndex(selectedIndex());
      revealActive();
    },
  );

  const handleKeyDown = (event: KeyboardEvent) => {
    if (event.defaultPrevented || event.isComposing || event.altKey || event.metaKey || event.ctrlKey) return;
    const count = props.options.length;
    if (count === 0) return;

    if (!open()) {
      if (event.key === 'ArrowDown' || event.key === 'ArrowUp' || event.key === 'Enter' || event.key === ' ') {
        event.preventDefault();
        openMenu();
      }
      return;
    }

    if (event.key === 'Escape') {
      event.preventDefault();
      event.stopPropagation();
      closeMenu(true);
    } else if (event.key === 'ArrowDown') {
      event.preventDefault();
      setActiveIndex((prev) => (prev + 1) % count);
    } else if (event.key === 'ArrowUp') {
      event.preventDefault();
      setActiveIndex((prev) => (prev - 1 + count) % count);
    } else if (event.key === 'Home') {
      event.preventDefault();
      setActiveIndex(0);
    } else if (event.key === 'End') {
      event.preventDefault();
      setActiveIndex(count - 1);
    } else if (event.key === 'Enter' || event.key === ' ') {
      event.preventDefault();
      const chosen = props.options[activeIndex()];
      if (chosen) commit(chosen);
    } else if (event.key === 'Tab') {
      closeMenu(false);
    }
  };

  return (
    <span class={`cw-select-wrap${props.class ? ` ${props.class}` : ''}`}>
      <button
        ref={triggerRef}
        type="button"
        class="cw-select"
        role="combobox"
        aria-label={props.label}
        aria-haspopup="listbox"
        aria-expanded={open() ? 'true' : 'false'}
        aria-controls={listboxId}
        aria-activedescendant={open() ? optionId(activeIndex()) : undefined}
        data-open={open() ? 'true' : undefined}
        data-value={props.value}
        disabled={props.disabled}
        onClick={toggleMenu}
        onKeyDown={handleKeyDown}
      >
        <span class="cw-select__value">{props.triggerLabel ?? selectedLabel()}</span>
        <IconChevronDown class="cw-select__chevron" />
      </button>

      <div
        ref={menuRef}
        id={listboxId}
        class="cw-select__menu"
        role="listbox"
        aria-label={props.label}
        popover="manual"
        data-open={open() ? 'true' : undefined}
      >
        <For each={props.options}>
          {(option, index) => {
            const isSelected = () => option.value === props.value;
            const isActive = () => index() === activeIndex();
            return (
              <button
                type="button"
                role="option"
                id={optionId(index())}
                tabindex="-1"
                class="cw-select__option"
                aria-selected={isSelected() ? 'true' : 'false'}
                aria-disabled={option.disabled ? 'true' : undefined}
                data-active={isActive() ? 'true' : undefined}
                onMouseMove={() => setActiveIndex(index())}
                onMouseDown={(event) => event.preventDefault()}
                onClick={() => commit(option)}
              >
                <span class="cw-select__option-label">{option.label}</span>
                <Show when={isSelected()}>
                  <IconCheck class="cw-select__check" />
                </Show>
              </button>
            );
          }}
        </For>
      </div>
    </span>
  );
}

export const selectFieldMeta = {
  name: 'SelectField',
  status: 'alpha',
  summary: '선택지가 많을 때 쓰는 토큰화 커스텀 드롭다운. 옵션이 2~4개면 SegmentedControl을 우선한다.',
  tokens: [
    'select.height.sm',
    'select.padding-x',
    'select.padding-inline-end',
    'select.fg.default',
    'select.bg.*',
    'select.border.*',
    'select.icon.*',
    'select.focus.ring',
    'select.radius',
    'dropdown.menu.*',
    'dropdown.item.*',
    'dropdown.check.*',
  ],
} as const;
