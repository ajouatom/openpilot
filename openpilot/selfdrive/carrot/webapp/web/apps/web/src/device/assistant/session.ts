// Written by the installed web's assistant.js. Android transfers this entry between origins.
const sessionKey = 'carrot.assistant.session.v1';
const stores = ['localStorage', 'sessionStorage'] as const;

function validToken(value: unknown): value is string {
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
