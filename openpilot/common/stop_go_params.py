DEFAULT_STRENGTH = 5


def read_stop_go_strengths(params):
  stop = params.get("StopGoStopStrength", return_default=True)
  start = params.get("StopGoStartStrength", return_default=True)
  return min(10, max(0, stop)), min(10, max(0, start))
