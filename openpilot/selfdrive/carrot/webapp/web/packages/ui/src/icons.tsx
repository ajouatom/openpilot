interface IconProps {
  class?: string;
}

function iconClass(extra?: string): string {
  return extra ? `cw-icon ${extra}` : 'cw-icon';
}

function strokeProps(extra?: string) {
  return {
    class: iconClass(extra),
    viewBox: '0 0 24 24',
    fill: 'none',
    stroke: 'currentColor',
    'stroke-width': '1.8',
    'stroke-linecap': 'round',
    'stroke-linejoin': 'round',
    'aria-hidden': 'true',
    focusable: 'false',
  } as const;
}

export function IconSend(props: IconProps) {
  return (
    <svg {...strokeProps(props.class)}>
      <path d="m21 3-7 18-4-7-7-4 18-7Zm0 0L10 14" />
    </svg>
  );
}

export function IconDownload(props: IconProps) {
  return (
    <svg {...strokeProps(props.class)}>
      <path d="M12 3v12m-5-5 5 5 5-5M4 15v4a2 2 0 0 0 2 2h12a2 2 0 0 0 2-2v-4" />
    </svg>
  );
}

export function IconExpand(props: IconProps) {
  return <svg {...strokeProps(props.class)}><path d="M4 9V4h5m6 0h5v5m0 6v5h-5M9 20H4v-5" /></svg>;
}

export function IconCollapse(props: IconProps) {
  return <svg {...strokeProps(props.class)}><path d="M9 4v5H4m16 0h-5V4M4 15h5v5m6 0v-5h5" /></svg>;
}

export function IconSearch(props: IconProps) {
  return (
    <svg {...strokeProps(props.class)}>
      <circle cx="10.5" cy="10.5" r="6.5" />
      <path d="m15.5 15.5 4.5 4.5" />
    </svg>
  );
}

export function IconClose(props: IconProps) {
  return (
    <svg {...strokeProps(props.class)}>
      <path d="M6 6l12 12M18 6 6 18" />
    </svg>
  );
}

export function IconSun(props: IconProps) {
  return (
    <svg {...strokeProps(props.class)}>
      <circle cx="12" cy="12" r="4" />
      <path d="M12 2.5v2.2M12 19.3v2.2M2.5 12h2.2M19.3 12h2.2M5.3 5.3l1.55 1.55M17.15 17.15l1.55 1.55M18.7 5.3l-1.55 1.55M6.85 17.15 5.3 18.7" />
    </svg>
  );
}

export function IconMoon(props: IconProps) {
  return (
    <svg {...strokeProps(props.class)}>
      <path d="M19.5 14.2A8 8 0 0 1 9.8 4.5a8 8 0 1 0 9.7 9.7Z" />
    </svg>
  );
}

export function IconChevronRight(props: IconProps) {
  return (
    <svg {...strokeProps(props.class)}>
      <path d="m9 6 6 6-6 6" />
    </svg>
  );
}

export function IconChevronDown(props: IconProps) {
  return (
    <svg {...strokeProps(props.class)}>
      <path d="m6 9 6 6 6-6" />
    </svg>
  );
}

export function IconStar(props: IconProps) {
  return (
    <svg {...strokeProps(props.class)}>
      <path d="m12 3.7 2.55 5.17 5.7.83-4.13 4.02.98 5.68L12 16.72 6.9 19.4l.98-5.68L3.75 9.7l5.7-.83L12 3.7Z" />
    </svg>
  );
}

export function IconStarFilled(props: IconProps) {
  return (
    <svg {...strokeProps(props.class)} fill="currentColor" stroke="none">
      <path d="m12 3.7 2.55 5.17 5.7.83-4.13 4.02.98 5.68L12 16.72 6.9 19.4l.98-5.68L3.75 9.7l5.7-.83L12 3.7Z" />
    </svg>
  );
}

export function IconDrive(props: IconProps) {
  return (
    <svg {...strokeProps(props.class)}>
      <circle cx="12" cy="12" r="8.2" />
      <path d="m12 12 4-4M12 12v4.5" />
    </svg>
  );
}

export function IconLogs(props: IconProps) {
  return (
    <svg {...strokeProps(props.class)}>
      <rect x="3.5" y="5" width="17" height="14" rx="2" />
      <path d="M7 9.5h10M7 13h6M7 16h4" />
    </svg>
  );
}

export function IconSettings(props: IconProps) {
  return (
    <svg {...strokeProps(props.class)}>
      <path d="M4 7h8M16 7h4M4 12h3M11 12h9M4 17h10M18 17h2M14 5v4M9 10v4M16 15v4" />
    </svg>
  );
}

export function IconSystem(props: IconProps) {
  return (
    <svg {...strokeProps(props.class)}>
      <rect x="6" y="6" width="12" height="12" rx="2" />
      <path d="M9.5 3.5v2.5M14.5 3.5v2.5M9.5 18v2.5M14.5 18v2.5M3.5 9.5H6M3.5 14.5H6M18 9.5h2.5M18 14.5h2.5" />
    </svg>
  );
}

export function IconTerminal(props: IconProps) {
  return (
    <svg {...strokeProps(props.class)}>
      <rect x="2.5" y="4" width="19" height="16" rx="2.5" />
      <path d="m6.5 9 3 3-3 3M12 15h5" />
    </svg>
  );
}

export function IconBookmark(props: IconProps) {
  return (
    <svg {...strokeProps(props.class)}>
      <path d="M6 20V5a2 2 0 0 1 2-2h8a2 2 0 0 1 2 2v15l-6-4-6 4Z" />
    </svg>
  );
}

export function IconCheck(props: IconProps) {
  return (
    <svg {...strokeProps(props.class)}>
      <path d="m5 12.5 4.5 4.5L19 7" />
    </svg>
  );
}

export function IconReset(props: IconProps) {
  return (
    <svg {...strokeProps(props.class)}>
      <path d="M4.5 12a7.5 7.5 0 1 0 2.2-5.3L4.5 8.9" />
      <path d="M4.5 4.5v4.4h4.4" />
    </svg>
  );
}

export function IconChevronLeft(props: IconProps) {
  return (
    <svg {...strokeProps(props.class)}>
      <path d="m15 6-6 6 6 6" />
    </svg>
  );
}

export function IconCar(props: IconProps) {
  return (
    <svg {...strokeProps(props.class)}>
      <path d="M4.5 15.5v-3l1.8-4.2a1.5 1.5 0 0 1 1.4-.9h8.6a1.5 1.5 0 0 1 1.4.9l1.8 4.2v3" />
      <path d="M3.5 15.5h17v3.2h-2.3v-1.5H5.8v1.5H3.5v-3.2ZM6.5 12h11" />
      <path d="M7 17.2h.01M17 17.2h.01" />
    </svg>
  );
}

export function IconBell(props: IconProps) {
  return (
    <svg {...strokeProps(props.class)}>
      <path d="M6.2 15.8V11a5.8 5.8 0 0 1 11.6 0v4.8l1.5 2H4.7l1.5-2Z" />
      <path d="M9.8 20.2a2.4 2.4 0 0 0 4.4 0" />
    </svg>
  );
}

export function IconRecord(props: IconProps) {
  return (
    <svg {...strokeProps(props.class)}>
      <circle cx="12" cy="12" r="9" />
      <circle cx="12" cy="12" r="5" fill="currentColor" stroke="none" />
    </svg>
  );
}

export function IconSound(props: IconProps) {
  return (
    <svg {...strokeProps(props.class)}>
      <path d="M4 9.5h3.2L11.5 6v12l-4.3-3.5H4z" />
      <path d="M15 9.2a4 4 0 0 1 0 5.6M17.6 6.8a7.4 7.4 0 0 1 0 10.4" />
    </svg>
  );
}

export function IconSoundOff(props: IconProps) {
  return (
    <svg {...strokeProps(props.class)}>
      <path d="M4 9.5h3.2L11.5 6v12l-4.3-3.5H4z" />
      <path d="m15 9.5 5 5M20 9.5l-5 5" />
    </svg>
  );
}

export function IconLayout(props: IconProps) {
  return (
    <svg {...strokeProps(props.class)}>
      <rect x="3.5" y="5" width="17" height="14" rx="2" />
      <path d="M12 5v14M12 9.5h8.5" />
    </svg>
  );
}

export function IconDisplay(props: IconProps) {
  return (
    <svg {...strokeProps(props.class)}>
      <rect x="3" y="4.5" width="18" height="12.5" rx="2" />
      <path d="M8.5 20h7M12 17v3M7.5 8.5h4M7.5 11.5h9M13.5 8.5h3" />
    </svg>
  );
}

export function IconPlay(props: IconProps) {
  return (
    <svg {...strokeProps(props.class)} fill="currentColor" stroke="none">
      <path d="M8 5.5v13l10.5-6.5L8 5.5Z" />
    </svg>
  );
}

export function IconPause(props: IconProps) {
  return (
    <svg {...strokeProps(props.class)} fill="currentColor" stroke="none">
      <path d="M7 5.5h3.5v13H7zM13.5 5.5H17v13h-3.5z" />
    </svg>
  );
}

export function IconSkipPrevious(props: IconProps) {
  return (
    <svg {...strokeProps(props.class)}>
      <path d="M6.5 6v12" />
      <path d="M17.5 6.5 9.5 12l8 5.5v-11Z" fill="currentColor" stroke="none" />
    </svg>
  );
}

export function IconSkipNext(props: IconProps) {
  return (
    <svg {...strokeProps(props.class)}>
      <path d="M17.5 6v12" />
      <path d="M6.5 6.5 14.5 12l-8 5.5v-11Z" fill="currentColor" stroke="none" />
    </svg>
  );
}

export function IconCamera(props: IconProps) {
  return (
    <svg {...strokeProps(props.class)}>
      <path d="M4 8.5h3l1.4-2h7.2l1.4 2h3a1.5 1.5 0 0 1 1.5 1.5v7.5A1.5 1.5 0 0 1 20 19H4a1.5 1.5 0 0 1-1.5-1.5V10A1.5 1.5 0 0 1 4 8.5Z" />
      <circle cx="12" cy="13.5" r="3.2" />
    </svg>
  );
}

export function IconAlert(props: IconProps) {
  return (
    <svg {...strokeProps(props.class)}>
      <path d="M12 4 3.5 19h17L12 4Z" />
      <path d="M12 9.5v4.5M12 16.7h.01" />
    </svg>
  );
}

export function IconInfo(props: IconProps) {
  return (
    <svg {...strokeProps(props.class)}>
      <circle cx="12" cy="12" r="8.5" />
      <path d="M12 11v5M12 7.8h.01" />
    </svg>
  );
}

export function IconSwap(props: IconProps) {
  return (
    <svg {...strokeProps(props.class)}>
      <path d="M4 8.5h13.5M14 5l3.5 3.5L14 12M20 15.5H6.5M10 12l-3.5 3.5L10 19" />
    </svg>
  );
}

export function IconNavigation(props: IconProps) {
  return (
    <svg {...strokeProps(props.class)}>
      <path d="m12 3.5 6.5 16.5-6.5-4-6.5 4L12 3.5Z" />
    </svg>
  );
}

export function IconInsights(props: IconProps) {
  return (
    <svg {...strokeProps(props.class)}>
      <path d="M3.5 19.5h17" />
      <path d="M6 16V11M10.5 16V6.5M15 16v-7M19.5 16V4.5" />
    </svg>
  );
}

export function IconMoreVertical(props: IconProps) {
  return (
    <svg {...strokeProps(props.class)}>
      <circle cx="12" cy="5.5" r="1.4" fill="currentColor" stroke="none" />
      <circle cx="12" cy="12" r="1.4" fill="currentColor" stroke="none" />
      <circle cx="12" cy="18.5" r="1.4" fill="currentColor" stroke="none" />
    </svg>
  );
}
