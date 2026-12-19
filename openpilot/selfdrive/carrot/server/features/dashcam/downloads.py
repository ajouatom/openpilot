"""Preview and stream original dashcam files for a local time range.

The web page sends each boundary with its browser's UTC offset; a boundary
without one (an older cached page) is KST, as that page labels it.
"""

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
from typing import BinaryIO

from aiohttp import web

from .catalog import (
  QCAMERA_UPLOAD_NAMES, QLOG_SOURCE_NAMES, RLOG_SOURCE_NAMES,
  ROAD_CAMERA_SOURCE_NAMES, WIDE_CAMERA_SOURCE_NAMES, artifact_locks, compute_segment_times,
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
LOCAL_TIMESTAMP = re.compile(r"[0-9]{4}-[0-9]{2}-[0-9]{2}T[0-9]{2}:[0-9]{2}(?::[0-9]{2})?(?:[+ -](?:0[0-9]|1[0-4]):[0-5][0-9])?")


def _boundary(value: str) -> datetime:
  """`+` arrives as a space when a client sends it unescaped in a query."""
  if not LOCAL_TIMESTAMP.fullmatch(value):
    raise ValueError
  text = value[:-6] + "+" + value[-5:] if len(value) in (22, 25) and value[-6] == " " else value
  moment = datetime.fromisoformat(text)
  return moment if moment.tzinfo else moment.replace(tzinfo=KST)


def _zone_label(moment: datetime) -> str:
  offset = moment.utcoffset()
  if offset == KST.utcoffset(None):
    return "KST"
  minutes = int(offset.total_seconds()) // 60
  sign = "-" if minutes < 0 else "+"
  return f"UTC{sign}{abs(minutes) // 60:02d}{abs(minutes) % 60:02d}"


def _segment_folder(segment: str) -> Path:
  if not SEGMENT_NAME.fullmatch(segment):
    raise web.HTTPBadRequest(text="bad segment name")
  folder = Path(segment_dir(segment))
  if folder.resolve() != folder.parent.resolve() / segment:
    raise web.HTTPNotFound(text="segment not found")
  return folder


def _recorded_artifacts(segment: str, kinds: tuple[str, ...]) -> dict[str, tuple[Path, int]]:
  try:
    folder = _segment_folder(segment)
    with os.scandir(folder) as entries:
      names = {entry.name: entry for entry in entries}
      selected = {}
      for kind in kinds:
        for name in ARTIFACTS.get(kind, ()):
          entry = names.get(name)
          if entry is None or any(lock in names for lock in artifact_locks(name)):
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


def _download_status(request: web.Request, details: os.stat_result, etag: str) -> int:
  def matches(tags, weak: bool) -> bool:
    return any(tag.value == "*" or (tag.value == etag and (weak or not tag.is_weak)) for tag in tags)

  if request.if_match is not None:
    if not matches(request.if_match, weak=False):
      return 412
  elif request.if_unmodified_since is not None and details.st_mtime > request.if_unmodified_since.timestamp():
    return 412
  if request.if_none_match is not None:
    if matches(request.if_none_match, weak=True):
      return 304
  elif request.if_modified_since is not None and details.st_mtime <= request.if_modified_since.timestamp():
    return 304
  return 200


def _download_range(request: web.Request, details: os.stat_result, etag: str) -> tuple[int, int, int]:
  size = details.st_size
  status = _download_status(request, details, etag)
  if status != 200:
    return status, 0, 0
  raw = request.headers.get("Range")
  if raw is None:
    return 200, 0, size
  validator = request.headers.get("If-Range")
  if validator is not None and validator != f'"{etag}"':
    if request.if_range is None or details.st_mtime > request.if_range.timestamp():
      return 200, 0, size
  try:
    # http_range normalizes a zero-length suffix to slice(0, None).
    if re.fullmatch(r"bytes=-0+", raw, re.IGNORECASE) or len(request.headers.getall("Range")) != 1:
      raise ValueError
    start, end, _ = request.http_range.indices(size)
    if start >= end:
      raise ValueError
  except ValueError:
    return 416, 0, 0
  return 206, start, end - start


async def _stream_bytes(response: web.StreamResponse, file: BinaryIO, remaining: int) -> None:
  while remaining:
    data = await asyncio.to_thread(file.read, min(CHUNK_SIZE, remaining))
    if not data:
      raise OSError("recording truncated during download")
    await response.write(data)
    remaining -= len(data)


async def download_artifact(request: web.Request) -> web.StreamResponse:
  segment = request.match_info["segment"]
  kind = request.match_info["kind"].strip()
  artifacts = await asyncio.to_thread(_recorded_artifacts, segment, (kind,))
  if kind not in artifacts:
    raise web.HTTPNotFound(text="artifact not found")
  path, _ = artifacts[kind]
  # Pin the same validated descriptor for metadata, range checks and all reads.
  # A path-based FileResponse can reopen a replacement or a compressed sibling.
  try:
    file, details = await asyncio.to_thread(_open_recording, path)
  except (OSError, web.HTTPNotFound):
    raise web.HTTPNotFound(text="artifact not found") from None
  with file:
    etag = f"{details.st_mtime_ns:x}-{details.st_size:x}"
    status, offset, count = _download_range(request, details, etag)
    response = web.StreamResponse(status=status, headers={
      **DOWNLOAD_HEADERS,
      "Content-Type": mimetypes.guess_type(path)[0] or "application/octet-stream",
      "Content-Disposition": f'attachment; filename="{segment}--{path.name}"',
      "Accept-Ranges": "bytes",
    })
    response.etag = etag
    response.last_modified = details.st_mtime
    if status == 416:
      response.headers["Content-Range"] = f"bytes */{details.st_size}"
    elif status == 206:
      response.headers["Content-Range"] = f"bytes {offset}-{offset + count - 1}/{details.st_size}"
    if status != 304:
      response.content_length = count
    if offset and request.method != "HEAD":
      await asyncio.to_thread(file.seek, offset)
    await response.prepare(request)
    if request.method != "HEAD":
      await _stream_bytes(response, file, count)
    return response


def _range_query(request: web.Request) -> tuple[int, int, tuple[str, ...]]:
  def epoch(key: str) -> int:
    values = request.query.getall(key, ())
    if len(values) != 1:
      raise ValueError
    return int(_boundary(values[0]).timestamp())

  try:
    start, end = epoch("start"), epoch("end")
  except (ValueError, OverflowError, OSError):
    raise web.HTTPBadRequest(text="invalid date or time") from None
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
  # On the device, open the directory and basename separately so replacing
  # either with a symlink between preview and streaming cannot change the source.
  folder_fd = None
  try:
    if os.open in os.supports_dir_fd:
      folder_fd = os.open(path.parent, os.O_RDONLY | os.O_DIRECTORY | os.O_NOFOLLOW)
      fd = os.open(path.name, os.O_RDONLY | os.O_NOFOLLOW | os.O_NONBLOCK, dir_fd=folder_fd)
    else:
      folder = _segment_folder(path.parent.name)
      if (folder / path.name).resolve() != folder.resolve() / path.name:
        raise FileNotFoundError(path.name)
      fd = os.open(path, os.O_RDONLY | getattr(os, "O_BINARY", 0))

    try:
      details = os.fstat(fd)
      if not stat.S_ISREG(details.st_mode) or not details.st_size:
        raise FileNotFoundError(path.name)
      for lock in artifact_locks(path.name):
        try:
          os.stat(lock if folder_fd is not None else path.parent / lock, dir_fd=folder_fd, follow_symlinks=False)
        except FileNotFoundError:
          continue
        raise FileNotFoundError(path.name)
      return os.fdopen(fd, "rb"), details
    except BaseException:
      os.close(fd)
      raise
  finally:
    if folder_fd is not None:
      os.close(folder_fd)


async def _tar_member(response: web.StreamResponse, name: str, size: int, mtime: int = 0) -> None:
  info = tarfile.TarInfo(name)
  info.size = size
  info.mtime = mtime
  await response.write(info.tobuf())


async def download_range(request: web.Request, routes) -> web.StreamResponse:
  plan, paths = await _request_plan(request, routes)
  if not paths:
    raise web.HTTPNotFound(text="no recordings available for this range")
  # Reuse the validated local dates even at the lower UTC conversion boundary.
  start = _boundary(request.query["start"])
  end = _boundary(request.query["end"])
  response = web.StreamResponse(headers={
    **DOWNLOAD_HEADERS,
    "Content-Type": "application/x-tar",
    "Content-Disposition": f'attachment; filename="carrot-{start.year:04d}{start:%m%d-%H%M%S}_{end.year:04d}{end:%m%d-%H%M%S}-{_zone_label(start)}.tar"',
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
      await _stream_bytes(response, file, details.st_size)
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
