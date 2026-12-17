"""Preview and stream original dashcam files for a KST time range."""

import asyncio
from collections import Counter
from datetime import datetime, timedelta, timezone
import json
import mimetypes
import os
from pathlib import Path
import re
import stat
import tarfile

from aiohttp import web

from .catalog import (
  QCAMERA_UPLOAD_NAMES, QLOG_SOURCE_NAMES, RLOG_SOURCE_NAMES,
  ROAD_CAMERA_SOURCE_NAMES, WIDE_CAMERA_SOURCE_NAMES, compute_segment_times,
)
from .paths import segment_dir


ARTIFACTS = {
  "road": ROAD_CAMERA_SOURCE_NAMES,
  "wide": WIDE_CAMERA_SOURCE_NAMES,
  "qcamera": QCAMERA_UPLOAD_NAMES,
  "rlog": RLOG_SOURCE_NAMES,
  "qlog": QLOG_SOURCE_NAMES,
}
RANGE_KINDS = ("road", "wide", "rlog")
KST = timezone(timedelta(hours=9))
CHUNK_SIZE = 1024 * 1024
DOWNLOAD_HEADERS = {"Cache-Control": "no-store", "X-Content-Type-Options": "nosniff"}
SEGMENT_NAME = re.compile(r"[A-Za-z0-9_.-]+--[0-9]+")
LOCAL_TIMESTAMP = re.compile(r"[0-9]{4}-[0-9]{2}-[0-9]{2}T[0-9]{2}:[0-9]{2}(?::[0-9]{2})?")


def _segment_folder(segment: str) -> Path:
  if not SEGMENT_NAME.fullmatch(segment):
    raise web.HTTPBadRequest(text="bad segment name")
  folder = Path(segment_dir(segment))
  if folder.resolve() != folder.parent.resolve() / segment:
    raise web.HTTPNotFound(text="segment not found")
  return folder


def _artifact_locks(name: str) -> tuple[str, ...]:
  # loggerd holds rlog.lock for the whole segment. File-specific markers
  # apply only to the recording named by the full basename or its stem.
  return ("rlog.lock", f"{name}.lock", f"{name.split('.', 1)[0]}.lock")


def _recorded_artifacts(segment: str, kinds: tuple[str, ...]) -> dict[str, tuple[Path, int]]:
  try:
    folder = _segment_folder(segment)
    with os.scandir(folder) as entries:
      names = {entry.name: entry for entry in entries}
      selected = {}
      for kind in kinds:
        for name in ARTIFACTS.get(kind, ()):
          entry = names.get(name)
          if entry is None or any(lock in names for lock in _artifact_locks(name)):
            continue
          try:
            details = entry.stat(follow_symlinks=False)
          except OSError:
            continue
          if stat.S_ISREG(details.st_mode) and details.st_size > 0:
            selected[kind] = (folder / name, details.st_size)
            break
      return selected
  except (OSError, web.HTTPNotFound):
    # Retention can remove a segment while it is being enumerated.
    return {}


async def download_artifact(request: web.Request) -> web.FileResponse:
  segment = request.match_info["segment"]
  kind = request.match_info["kind"].strip()
  artifacts = await asyncio.to_thread(_recorded_artifacts, segment, (kind,))
  if kind not in artifacts:
    raise web.HTTPNotFound(text="artifact not found")
  path, _ = artifacts[kind]
  return web.FileResponse(path, headers={
    **DOWNLOAD_HEADERS,
    "Content-Type": mimetypes.guess_type(path)[0] or "application/octet-stream",
    "Content-Disposition": f'attachment; filename="{segment}--{path.name}"',
  })


def _range_query(request: web.Request) -> tuple[int, int, tuple[str, ...]]:
  def epoch(key: str) -> int:
    value = request.query.get(key, "")
    if not LOCAL_TIMESTAMP.fullmatch(value):
      raise ValueError
    return int(datetime.fromisoformat(value).replace(tzinfo=KST).timestamp())

  try:
    start, end = epoch("start"), epoch("end")
  except (ValueError, OverflowError, OSError):
    raise web.HTTPBadRequest(text="invalid KST date or time") from None
  if start >= end:
    raise web.HTTPBadRequest(text="end must be after start")
  requested = set(request.query.getall("kind", ()))
  if not requested or requested.difference(RANGE_KINDS):
    raise web.HTTPBadRequest(text="choose road, wide or rlog")
  return start, end, tuple(kind for kind in RANGE_KINDS if kind in requested)


def _coverage(segments: list[dict], start: int, end: int) -> tuple[list[dict], list[dict]]:
  included = []
  gaps = []
  cursor = start
  for segment in segments:
    if not segment["files"]:
      continue
    first, last = segment["startEpoch"], segment["endEpoch"]
    if included and first <= included[-1]["endEpoch"]:
      included[-1]["endEpoch"] = max(included[-1]["endEpoch"], last)
    else:
      included.append({"startEpoch": first, "endEpoch": last})
    if first > cursor:
      gaps.append({"startEpoch": cursor, "endEpoch": first})
    cursor = max(cursor, last)
  if cursor < end:
    gaps.append({"startEpoch": cursor, "endEpoch": end})
  return included, gaps


def range_plan(routes: list[dict], start: int, end: int, kinds: tuple[str, ...]) -> tuple[dict, list[tuple[Path, str]]]:
  segments = []
  paths = {}
  untimed = 0
  for route in routes:
    names = [name for name in route.get("segmentFolders") or [] if SEGMENT_NAME.fullmatch(name)]
    times = compute_segment_times(names)
    untimed += len(names) - len(times)
    for segment, bounds in times.items():
      if not (bounds["startEpoch"] < end and bounds["endEpoch"] > start):
        continue
      artifacts = _recorded_artifacts(segment, kinds)
      paths[segment] = artifacts
      segments.append({
        "segment": segment,
        **bounds,
        "files": {kind: path.name for kind, (path, _) in artifacts.items()},
        "missing": [kind for kind in kinds if kind not in artifacts],
      })

  segments.sort(key=lambda item: (item["startEpoch"], item["endEpoch"], item["segment"]))
  included, gaps = _coverage(segments, start, end)
  missing = Counter(kind for item in segments for kind in item["missing"])
  ordered_files = [(path, kind, size) for item in segments for kind, (path, size) in paths[item["segment"]].items()]
  return {
    "requested": {"startEpoch": start, "endEpoch": end},
    "kinds": kinds,
    "segments": segments,
    "included": included,
    "gaps": gaps,
    "untimedCount": untimed,
    "missing": {kind: missing[kind] for kind in kinds},
    "fileCount": len(ordered_files),
    "bytes": sum(size for _, _, size in ordered_files),
  }, [(path, kind) for path, kind, _ in ordered_files]


async def _request_plan(request: web.Request, routes):
  start, end, kinds = _range_query(request)
  return await asyncio.to_thread(lambda: range_plan(routes(), start, end, kinds))


async def preview_range(request: web.Request, routes) -> web.Response:
  plan, _ = await _request_plan(request, routes)
  return web.json_response(plan, headers=DOWNLOAD_HEADERS)


def _open_recording(path: Path):
  # A range is planned before its members are opened. Honor locks that
  # appeared since planning so the manifest can report an omitted member.
  if any(os.path.lexists(path.parent / lock) for lock in _artifact_locks(path.name)):
    raise FileNotFoundError(path.name)
  # On the device, open the directory and basename separately so replacing
  # either with a symlink between preview and streaming cannot change the source.
  if os.open in os.supports_dir_fd:
    folder_fd = os.open(path.parent, os.O_RDONLY | os.O_DIRECTORY | os.O_NOFOLLOW)
    try:
      fd = os.open(path.name, os.O_RDONLY | os.O_NOFOLLOW | os.O_NONBLOCK, dir_fd=folder_fd)
    finally:
      os.close(folder_fd)
  else:
    folder = _segment_folder(path.parent.name)
    if (folder / path.name).resolve() != folder.resolve() / path.name:
      raise FileNotFoundError(path.name)
    fd = os.open(path, os.O_RDONLY | os.O_BINARY)

  try:
    details = os.fstat(fd)
    if not stat.S_ISREG(details.st_mode) or not details.st_size:
      raise FileNotFoundError(path.name)
    return os.fdopen(fd, "rb"), details
  except BaseException:
    os.close(fd)
    raise


async def _tar_member(response: web.StreamResponse, name: str, size: int, mtime: int = 0) -> None:
  info = tarfile.TarInfo(name)
  info.size = size
  info.mtime = mtime
  await response.write(info.tobuf())


async def download_range(request: web.Request, routes) -> web.StreamResponse:
  plan, paths = await _request_plan(request, routes)
  if not paths:
    raise web.HTTPNotFound(text="no recordings available for this range")
  start = datetime.fromtimestamp(plan["requested"]["startEpoch"], KST)
  end = datetime.fromtimestamp(plan["requested"]["endEpoch"], KST)
  response = web.StreamResponse(headers={
    **DOWNLOAD_HEADERS,
    "Content-Type": "application/x-tar",
    "Content-Disposition": f'attachment; filename="carrot-{start:%Y%m%d-%H%M%S}_{end:%Y%m%d-%H%M%S}-KST.tar"',
  })
  await response.prepare(request)
  omitted = []
  bytes_written = 0
  for path, kind in paths:
    try:
      file, details = await asyncio.to_thread(_open_recording, path)
    except (OSError, web.HTTPNotFound):
      omitted.append({"segment": path.parent.name, "kind": kind, "file": path.name})
      continue
    with file:
      await _tar_member(response, f"{path.parent.name}/{path.name}", details.st_size, int(details.st_mtime))
      remaining = details.st_size
      while remaining:
        data = await asyncio.to_thread(file.read, min(CHUNK_SIZE, remaining))
        if not data:
          raise OSError(f"recording truncated during download: {path.name}")
        await response.write(data)
        remaining -= len(data)
      if padding := -details.st_size % tarfile.BLOCKSIZE:
        await response.write(bytes(padding))
      bytes_written += details.st_size
  if omitted:
    by_segment = {item["segment"]: item for item in plan["segments"]}
    for item in omitted:
      segment = by_segment[item["segment"]]
      kind = item["kind"]
      segment["files"].pop(kind)
      segment["missing"].append(kind)
      plan["missing"][kind] += 1
    plan["included"], plan["gaps"] = _coverage(
      plan["segments"], plan["requested"]["startEpoch"], plan["requested"]["endEpoch"],
    )
    plan["fileCount"] -= len(omitted)
  manifest = json.dumps({**plan, "bytes": bytes_written, "omittedWhileStreaming": omitted}, indent=2).encode()
  await _tar_member(response, "manifest.json", len(manifest))
  await response.write(manifest)
  await response.write(bytes(-len(manifest) % tarfile.BLOCKSIZE + 2 * tarfile.BLOCKSIZE))
  return response
