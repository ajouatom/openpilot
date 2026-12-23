from openpilot.selfdrive.carrot.server.services.web_settings import read_web_settings
from openpilot.selfdrive.carrot.web_upload import DEFAULT_WEB_UPLOAD_URL, web_upload_settings


def test_shared_upload_destination_is_read_only(tmp_path, monkeypatch):
  monkeypatch.setenv("CARROT_DATA_DIR", str(tmp_path))
  monkeypatch.delenv("CARROT_WEB_UPLOAD_URL", raising=False)
  path = tmp_path / "state" / "web_settings.json"
  assert read_web_settings() == {"web_upload_url": DEFAULT_WEB_UPLOAD_URL}
  assert not path.parent.exists()
  path.parent.mkdir()
  for raw, expected in (
    ("{", DEFAULT_WEB_UPLOAD_URL),
    ("[]", DEFAULT_WEB_UPLOAD_URL),
    ('{"web_upload_url":"file:///invalid"}', DEFAULT_WEB_UPLOAD_URL),
    ('{"web_upload_url":"https://op.wjcloud.kr/"}', DEFAULT_WEB_UPLOAD_URL),
    ('{"toss_upload_url":"https://shind0.synology.me"}', DEFAULT_WEB_UPLOAD_URL),
    ('{"toss_upload_url":"https://old.invalid/"}', "https://old.invalid"),
    ('{"toss_upload_url":"https://old.invalid","web_upload_url":" https://new.invalid/ ","other":1}', "https://new.invalid"),
  ):
    path.write_text(raw, encoding="utf-8")
    assert read_web_settings() == {"web_upload_url": expected}
    assert web_upload_settings(read_web_settings())[0] == expected
    assert path.read_text(encoding="utf-8") == raw
  monkeypatch.setenv("CARROT_WEB_UPLOAD_URL", "https://managed.invalid")
  assert web_upload_settings(read_web_settings())[0] == "https://managed.invalid"
