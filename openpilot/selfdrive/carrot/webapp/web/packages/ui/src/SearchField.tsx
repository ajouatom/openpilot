import { Show } from 'solid-js';
import { IconClose, IconSearch } from './icons';

export interface SearchFieldProps {
  value: string;
  onInput: (value: string) => void;
  placeholder: string;
  ariaLabel: string;
  clearLabel: string;
  autofocus?: boolean;
  class?: string;
  /** Receives the native input when mounted (used by dialogs for initial focus). */
  inputRef?: (element: HTMLInputElement) => void;
}

export function SearchField(props: SearchFieldProps) {
  let input: HTMLInputElement | undefined;

  return (
    <div class={`cw-search-field${props.class ? ` ${props.class}` : ''}`}>
      <span class="cw-search-field__icon" aria-hidden="true">
        <IconSearch />
      </span>
      <input
        ref={(element) => {
          input = element;
          props.inputRef?.(element);
        }}
        class="cw-search-field__input"
        type="search"
        value={props.value}
        placeholder={props.placeholder}
        aria-label={props.ariaLabel}
        data-autofocus={props.autofocus ? 'true' : undefined}
        autocomplete="off"
        autocapitalize="off"
        spellcheck={false}
        onInput={(event) => props.onInput(event.currentTarget.value)}
      />
      <Show when={props.value}>
        <button
          type="button"
          class="cw-search-field__clear"
          aria-label={props.clearLabel}
          onClick={() => {
            props.onInput('');
            input?.focus();
          }}
        >
          <IconClose class="cw-icon cw-icon--sm" />
        </button>
      </Show>
    </div>
  );
}

export const searchFieldMeta = {
  name: 'SearchField',
  status: 'alpha',
  summary: '검색 입력. 지우기 버튼은 값이 있을 때만 보이고 입력으로 포커스를 돌려준다.',
  tokens: [
    'search-field.height',
    'search-field.bg.default/hover',
    'search-field.border.*',
    'search-field.fg.*',
    'search-field.clear.*',
    'search-field.radius',
    'field.focus-ring',
  ],
} as const;
