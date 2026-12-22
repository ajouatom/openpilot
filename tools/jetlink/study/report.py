"""Compare participant-approved exports offline. Use one non-overlapping file per participant."""

import argparse
import json
from pathlib import Path

if __package__:
  from .score import HORIZONS, BANDS, SCALE, merge_summaries
else:
  from score import HORIZONS, BANDS, SCALE, merge_summaries


def show(doc):
  print("time_ms group n base_MAE px_MAE hybrid_MAE hold_MAE trend_MAE beat_hold beat_trend beat_px")
  for i, ms in enumerate(HORIZONS):
    part = doc["totals"][len(BANDS) * i : len(BANDS) * (i + 1)]
    for label, row in zip((*BANDS, "all"), [*part, [sum(col) for col in zip(*part)]], strict=True):
      n, *sums, hold, trend, px = row
      if n:
        print(ms, label, n, *(f"{s / (SCALE * n):.7f}" for s in sums), hold, trend, px)


def main():
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument("files", type=Path, nargs="+")
  args = parser.parse_args()
  data = []
  for p in args.files:
    if not p.is_file() or p.stat().st_size > 16384:
      parser.error("Expected a steering summary under 16 KiB.")
    value = json.loads(p.read_bytes())
    if value in data:
      parser.error("Duplicate summary. Select one export per participant.")
    checked = merge_summaries([value])
    if not checked:
      parser.error("No matching samples.")
    data.append(checked)
    print("File", len(data))
    show(checked)
  if len(data) > 1:
    print("Pooled by sample, not independent trips")
    show(merge_summaries(data))


if __name__ == "__main__":
  main()
