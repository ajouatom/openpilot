export type CarDevice = { address: string; name: string; paired: boolean; connected: boolean; uuids: string[] };

/** A2DP sink: what a car's hands-free or audio unit offers. */
export const AUDIO_SINK = '0000110b-0000-1000-8000-00805f9b34fb';
// BlueZ shows the address when the device sent no name.
const unnamed = /^([0-9a-f]{2}[-:]){5}[0-9a-f]{2}$/i;

/** Speakers first, then paired and named devices. Only the B1 board is left out: a car may not list its services
 * before pairing, so any device can be picked by its name. */
export function carDevices(devices: CarDevice[]) {
  const rank = (device: CarDevice) => device.uuids.includes(AUDIO_SINK) ? 0 : device.paired ? 1
    : unnamed.test(device.name || device.address) ? 3 : 2;
  return devices.filter(device => device.name !== 'Carrot-B1')
    .sort((a, b) => rank(a) - rank(b) || a.address.localeCompare(b.address));
}
