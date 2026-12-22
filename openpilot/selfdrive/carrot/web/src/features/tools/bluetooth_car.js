// A2DP sink: what a car's hands-free or audio unit offers.
export const AUDIO_SINK = "0000110b-0000-1000-8000-00805f9b34fb";
const UNNAMED = /^([0-9a-f]{2}[-:]){5}[0-9a-f]{2}$/i;  // BlueZ shows the address when the device sent no name

// Speakers first, then paired and named devices. Nothing but the B1 board is left out: a car may not list its services
// before pairing, so the user can pick any device by its name.
export function carDevices(devices) {
  const rank = (device) => {
    if (device.uuids?.includes(AUDIO_SINK)) return 0;
    if (device.paired) return 1;
    return UNNAMED.test(device.name || device.address) ? 3 : 2;
  };
  return devices.filter((device) => device.name !== "Carrot-B1").sort((a, b) => rank(a) - rank(b) || a.address.localeCompare(b.address));
}
