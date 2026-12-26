// Keep the comma settings mirror and the browser controls on separate routes.
export const systemPreferences = [
  { path: '/system/device', title: 'setupDevice', detail: 'setupDeviceDetails' },
  { path: '/system/navigation', title: 'prefNavigation', detail: 'setupNavigationDetails' },
] as const;

export const systemPreference = (path: string) => systemPreferences.find(item => item.path === path);
