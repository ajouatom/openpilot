import { Show } from 'solid-js';
import type { JSX } from '@solidjs/web';

export interface DriveLayoutSectionProps {
  title?: string;
  divided?: boolean;
  children: JSX.Element;
}

/** Token-backed section wrapper shared by the Drive layout dialog controls. */
export function DriveLayoutSection(props: DriveLayoutSectionProps) {
  return (
    <section
      class="drive-layout__section"
      data-divided={props.divided ? 'true' : undefined}
    >
      <Show when={props.title}>
        <h3 class="drive-layout__section-title">{props.title}</h3>
      </Show>
      {props.children}
    </section>
  );
}
