"""Independent lever inputs. Never infer driver action from lamp/SPAS output."""
from opendbc.car.hyundai.stalk_trial import crc

CLASSIC_STALK = 0x3C1
ALT_STALK = 0x417


def stalk_address(fingerprint, bus):
  messages = fingerprint.get(bus, {})
  # Bind at fingerprint time; never switch inputs during an output request.
  for address in (CLASSIC_STALK, ALT_STALK):
    if messages.get(address) == 8:
      return address
  return None


def decode_stalk(address, data):
  """Return (direction mask, one-touch mask), or None for an invalid frame.

  0x417 uses CRC8 polynomial 0x1D, initial 0, xor-out 0x30 (0x3C1 uses
  0x65). Its high-nibble event counter repeats while the switch is unchanged.
  Carnival captures distinguish short detents, a held right lever, repeated
  presses during lamp tails, and hazards without a lever press.
  """
  if len(data) != 8 or address not in (CLASSIC_STALK, ALT_STALK):
    return None
  if data[0] != (crc(data[1:]) ^ (0x55 if address == ALT_STALK else 0)):
    return None
  if address == ALT_STALK:
    direction = int(bool(data[5] & 4)) | (int(bool(data[5] & 16)) << 1)
    tap = int(bool(data[7] & 1)) | (int(bool(data[7] & 4)) << 1)
    if tap & ~direction:
      return None
  else:
    direction = int(bool(data[3] & 0x40)) | (int(bool(data[4] & 1)) << 1)
    tap = int(bool(data[4] & 0x10)) | (int(bool(data[4] & 0x40)) << 1)
  return direction, tap
