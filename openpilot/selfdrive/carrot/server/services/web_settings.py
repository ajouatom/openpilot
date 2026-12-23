"""Read the shared upload destination for carrot_man and process_crash."""
import json
import os
from pathlib import Path

from openpilot.selfdrive.carrot.web_upload import DEFAULT_WEB_UPLOAD_URL, normalize_base_url


def read_web_settings() -> dict[str, str]:
  path = Path(os.environ.get("CARROT_DATA_DIR", "/data/carrot")) / "state" / "web_settings.json"
  try:
    with path.open(encoding="utf-8") as stream:
      settings = json.load(stream)
    if not isinstance(settings, dict):
      settings = {}
    value = settings.get("web_upload_url", settings.get("toss_upload_url"))
    url = normalize_base_url(value, DEFAULT_WEB_UPLOAD_URL)
  except (OSError, ValueError, RecursionError):
    url = DEFAULT_WEB_UPLOAD_URL

  # Retired upload hosts now serve other content.
  if url.casefold() in {"https://op.wjcloud.kr", "https://shind0.synology.me"}:
    url = DEFAULT_WEB_UPLOAD_URL
  return {"web_upload_url": url}
