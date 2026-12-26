"""Discord account linking, triggered only by an explicit offroad submission."""
import hashlib
import re
import threading

import requests

PAIR_URL = "https://g4nas.my/carrot/discord/v1/pair"


def device_id(params) -> str:
  dongle = (params.get("DongleId") or "").strip().lower()
  if re.fullmatch(r"[0-9a-f]{16}", dongle) and len(set(dongle)) > 1:
    return dongle
  serial = (params.get("HardwareSerial") or "").strip().lower()
  if len(serial) < 6 or len(set(serial)) < 3 or serial in ("unknown", "unregistereddevice", "abcdef", "serialno"):
    return ""
  # Do not send the raw hardware serial of an unregistered device.
  return "clone-" + hashlib.sha256(("carrot-discord-v1:" + serial).encode()).hexdigest()[:24]


class DiscordPairing:
  def __init__(self, params, offroad):
    self.params = params
    self.offroad = offroad
    self.status = ""
    self.busy = False

  def enabled(self):
    return not self.busy and self.offroad()

  def submit(self, code: str):
    if not self.enabled():
      return
    if not re.fullmatch(r"[0-9]{6}", code):
      self.status = "6 digits only"
      return
    identity = device_id(self.params)
    if not identity:
      self.status = "Use photo"
      return
    self.busy = True
    self.status = "Checking..."
    threading.Thread(target=self._send, args=(code, identity), daemon=True).start()

  def _send(self, code, identity):
    try:
      if not self.offroad():
        self.status = ""
        return
      response = requests.post(PAIR_URL, json={"code": code, "device": identity}, timeout=(4, 12), allow_redirects=False)
      self.status = {202: "검토 대기", 400: "Check code", 409: "Use photo", 429: "Wait 1 min"}.get(response.status_code, "Try again")
      if response.status_code == 202:
        body = response.json()
        if not isinstance(body, dict) or len(body) != 1 or body.get("pending") is not True:
          self.status = "Try again"
    except (requests.RequestException, ValueError, AttributeError):
      self.status = "Try again"
    finally:
      self.busy = False
