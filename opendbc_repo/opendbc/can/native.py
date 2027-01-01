"""Optional native CAN loops, selected once when the process starts."""
import os

from ._parser_update import update_frames as update_frames

Decoder = pack = raw_values = prepare = publish = None
if os.environ.get("CARROT_NATIVE_CPU", "1") != "0":
  try:
    from ._can_native import pack as pack, raw_values as raw_values
    from ._can_native import Decoder as Decoder
    from ._can_native import prepare as prepare
    from ._can_native import publish as publish
    from ._can_native import update_frames as update_frames
  except ImportError:
    pass

BACKEND = "cython" if pack is not None else "python"
