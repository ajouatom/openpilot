// Android transfers this entry between origins. Keep the same four fields
// and always ask the server before trusting a restored session or deadline.
export const sessionKey = 'carrot.assistant.session.v1';
const stores = ['localStorage', 'sessionStorage'] as const;
const roles = ['tools', 'drive', 'settings'];
const roleKey = (role: string) => 'carrot-assistant-' + role + '-v1';

export function validToken(value: unknown): value is string {
  return typeof value === 'string' && /^[A-Za-z0-9_-]{43}$/.test(value);
}

export function restoredToken(): string | undefined {
  for (const store of stores) {
    try {
      const saved = JSON.parse(window[store].getItem(sessionKey) ?? 'null');
      if (validToken(saved?.browser_token) && (saved.expires_at === null || Number.isFinite(saved.expires_at))) {
        return saved.browser_token;
      }
    } catch { /* Try the other store if access is blocked or the entry is damaged. */ }
  }
}

export function storeSession(browser_token: string, status: 'pending' | 'linked' | 'screen', expires_at: number | null) {
  const value = JSON.stringify({ browser_token, expires_at, connected: status !== 'pending', account_linked: status === 'linked' });
  for (const store of stores) {
    try {
      window[store].setItem(sessionKey, value);
    } catch { continue; }
    if (store === 'localStorage') {
      try { sessionStorage.removeItem(sessionKey); } catch { /* Storage is optional. */ }
    }
    return;
  }
}

export function clearSession() {
  for (const store of stores) {
    try { window[store].removeItem(sessionKey); } catch { /* Storage is optional. */ }
  }
}

export function disconnectCredentials() {
  const credentials: Record<string, string> = {};
  for (const role of roles) {
    try {
      const token = localStorage.getItem(roleKey(role));
      if (validToken(token)) credentials[role] = token;
    } catch { /* No readable credential for this role. */ }
  }
  return credentials;
}

export function clearCredentials(credentials: Record<string, string>) {
  for (const [role, token] of Object.entries(credentials)) {
    try {
      const key = roleKey(role);
      // A newer grant in another tab did not participate in this disconnect.
      if (localStorage.getItem(key) === token) localStorage.removeItem(key);
    } catch { /* Storage is optional. */ }
  }
}
