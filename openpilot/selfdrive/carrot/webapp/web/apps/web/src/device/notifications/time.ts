const steps = [['day', 86_400_000], ['hour', 3_600_000], ['minute', 60_000]] as const;

/** Device and browser clocks can differ. Show the date instead of naming a time in the future. */
export function relativeTime(then: number, now: number, locale: string): string {
  const age = now - then;
  if (age < -60_000)
    return new Intl.DateTimeFormat(locale, { dateStyle: 'short', timeStyle: 'short' }).format(then);
  const format = new Intl.RelativeTimeFormat(locale, { numeric: 'auto' });
  for (const [unit, size] of steps) if (age >= size) return format.format(-Math.floor(age / size), unit);
  return format.format(-Math.max(0, Math.floor(age / 1000)), 'second');
}
