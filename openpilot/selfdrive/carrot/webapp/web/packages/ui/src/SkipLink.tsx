/** Preserve the current route in hash-based apps. The target must be focusable. */
export function SkipLink(props: { targetId: string; label: string; linkRef?: (link: HTMLAnchorElement) => void }) {
  return (
    <a class="cw-skip-link" ref={el => props.linkRef?.(el)} href={'#' + props.targetId} onClick={(event) => {
      event.preventDefault();
      const target = document.getElementById(props.targetId);
      target?.focus({ preventScroll: true });
      target?.scrollIntoView({ block: 'start', behavior: 'instant' });
    }}>
      {props.label}
    </a>
  );
}

export const skipLinkMeta = {
  name: 'SkipLink',
  status: 'alpha',
  summary: 'Tab으로 표시하고 Enter로 상단 메뉴를 건너뜁니다. 현재 화면과 방문 기록을 유지합니다.',
  tokens: ['z.skip-link', 'bg.surface', 'fg.default', 'size.touch', 'focus.ring', 'shadow.floating'],
} as const;
