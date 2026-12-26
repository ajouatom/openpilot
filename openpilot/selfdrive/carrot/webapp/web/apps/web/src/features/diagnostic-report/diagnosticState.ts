import { createSignal } from 'solid-js';
import { mapboxConfigured, setMapboxConfigured } from '@/entities/destinations';

// Only fixture names and choices are kept. Neither manager accepts user-supplied secrets.
export const accounts = [
  { name: 'carrot-demo', fingerprints: ['ed25519 · DEMO-01'] },
  { name: 'garage-demo', fingerprints: ['ed25519 · DEMO-02', 'ecdsa · DEMO-03'] },
  { name: 'empty-demo', fingerprints: [] },
  { name: '-invalid-', fingerprints: [] },
];
export type Account = (typeof accounts)[number];
export const [account, setAccount] = createSignal<Account | null>(accounts[0]);
export const [secret, setSecret] = createSignal<string | null>(null);
const [publicId, setPublicId] = createSignal('A');
export const publicSample = () => mapboxConfigured() ? publicId() : null;
export function savePublic(value: string | null) {
  if (value) setPublicId(value);
  setMapboxConfigured(Boolean(value));
}
