"""Optional native CAN loops, selected once when the process starts."""
import os

Decoder = pack = raw_values = prepare = publish = None
if os.environ.get("CARROT_NATIVE_CPU", "1") != "0":
  try:
    from ._can_native import pack as pack, raw_values as raw_values
    from ._can_native import Decoder as Decoder
    from ._can_native import prepare as prepare
    from ._can_native import publish as publish
  except ImportError:
    pass

BACKEND = "cython" if pack is not None else "python"
