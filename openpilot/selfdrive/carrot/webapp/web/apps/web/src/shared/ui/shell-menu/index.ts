/** Shared by the shell, menu search and the device route resolver. */
export const primaryMenus = [
  { href: '/drive', labelKey: 'navDrive' },
  { href: '/logs', labelKey: 'navLogs' },
  { href: '/settings', labelKey: 'navSettings' },
  { href: '/system', labelKey: 'navSystem' },
  { href: '/terminal', labelKey: 'navTerminal' },
] as const;
