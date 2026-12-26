/** A visible label is preferred. Icon-only rows still require a name. */
export type ControlLabel =
  | { label: string; ariaLabel?: string }
  | { label?: undefined; ariaLabel: string };
