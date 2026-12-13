DEFAULT_STRENGTH = 5


def read_stop_go_strengths(params):
  # A missing/unparsable value or a minimal Params double (get_int/get_bool only, or get -> "", as in the
  # carcontroller tests) reads the default strength, which equals the pre-#625 constants.
  get = getattr(params, "get", None)

  def read(key):
    try:
      return min(10, max(0, int(get(key, return_default=True))))
    except (TypeError, ValueError):
      return DEFAULT_STRENGTH

  return read("StopGoStopStrength"), read("StopGoStartStrength")
