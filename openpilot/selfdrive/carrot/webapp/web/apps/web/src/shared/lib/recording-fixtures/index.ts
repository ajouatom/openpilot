// Shared only by the two mock gateways. Use local time like the recorder catalog.
export function localEpoch(
  year: number, monthIndex: number, day: number, hours: number, minutes: number, seconds: number,
): number {
  return Math.floor(new Date(year, monthIndex, day, hours, minutes, seconds).getTime() / 1000);
}

const segmentSeconds = 60;

// The review catalog exercises long lists without duplicating the two sample clips.
// Segment identity and clock still belong to the trip, not the sample media.
function trip(route: string, start: number, ids: number[], media: number[]) {
  const segments = ids.map((id, index) => {
    const startEpoch = start + index * segmentSeconds;
    return {
      index, startEpoch, endEpoch: startEpoch + segmentSeconds,
      replaySegmentId: 'seg-' + id, mediaId: media[index % media.length],
    };
  });
  return { route, segments };
}

const day = [1];
const evening = [4];
const range = (first: number, length: number) => Array.from({ length }, (_, index) => first + index);
const olderTrips = [8, 24, 6, 30, 15, 9, 18, 7, 20, 11].map((count, index) => {
  const isEvening = index % 2 === 1;
  const route = (11 - index).toString(16).padStart(8, '0') + '--' + (0x71ab98ef01 + index * 0x526dd87).toString(16);
  return trip(route, localEpoch(2026, 11, 17 - index, isEvening ? 19 : 8, (index * 7) % 28, 0),
    range(100 + index * 100, count), isEvening ? evening : day);
});

export const recordingFixtures = [
  trip('0000000d--c4ed939d0d', localEpoch(2026, 11, 19, 8, 12, 4), [1, 2, 3, ...range(6, 9)], day),
  trip('0000000c--7a1f8b2c4e', localEpoch(2026, 11, 18, 19, 40, 12), [4, 5], evening),
  ...olderTrips,
];
