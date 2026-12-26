import unittest
from unittest.mock import patch, Mock

from openpilot.selfdrive.ui.discord_pairing import DiscordPairing, device_id


class TestDiscordPairing(unittest.TestCase):
  def test_identity(self):
    self.assertEqual(device_id({"DongleId": "ABCDEF0123456789"}), "abcdef0123456789")
    clone = {"DongleId": "UnregisteredDevice", "HardwareSerial": "serial001"}
    self.assertRegex(device_id(clone), "^clone-[0-9a-f]{24}$")
    self.assertNotIn("serial001", device_id(clone))
    self.assertNotEqual(device_id(clone), device_id({"HardwareSerial": "serial002"}))
    self.assertFalse(device_id({"HardwareSerial": "unknown"}))

  @patch("openpilot.selfdrive.ui.discord_pairing.requests.post")
  def test_result(self, post):
    pairing = DiscordPairing({}, lambda: True)
    for status, text in [(202, "검토 대기"), (400, "Check code"), (409, "Use photo"), (429, "Wait 1 min"), (503, "Try again")]:
      post.return_value = Mock(status_code=status)
      post.return_value.json.return_value = {"pending": True}
      pairing._send("000123", "abcdef0123456789")
      self.assertEqual(pairing.status, text)
      self.assertEqual(post.call_args.kwargs["json"]["code"], "000123")
      self.assertFalse(post.call_args.kwargs["allow_redirects"])

  @patch("openpilot.selfdrive.ui.discord_pairing.requests.post")
  def test_start_before_worker_and_invalid_responses(self, post):
    pairing = DiscordPairing({}, lambda: False)
    pairing.busy = True
    pairing._send("000123", "abcdef0123456789")
    post.assert_not_called()
    self.assertFalse(pairing.busy)
    pairing.offroad = lambda: True
    post.return_value.status_code = 202
    for body in (None, [], {"pending": 1}, {"pending": True, "extra": True}):
      post.return_value.json.return_value = body
      pairing._send("000123", "abcdef0123456789")
      self.assertEqual(pairing.status, "Try again")

  @patch("openpilot.selfdrive.ui.discord_pairing.threading.Thread")
  def test_offroad_only(self, worker):
    pairing = DiscordPairing({"DongleId": "abcdef0123456789"}, lambda: False)
    pairing.submit("000123")
    pairing.offroad = lambda: True
    for invalid in ["123", "0123456", "12345a", "１２３４５６"]:
      pairing.submit(invalid)
    worker.assert_not_called()
    pairing.submit("000123")
    pairing.submit("000123")
    worker.return_value.start.assert_called_once()
