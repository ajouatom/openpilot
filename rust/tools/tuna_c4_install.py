"""Prepare and activate the precompiled comma 4 runtime on AGNOS."""

import argparse
import fcntl
import json
import os
from pathlib import Path, PurePosixPath
import re
import shutil
import stat
import subprocess
import sys
import tarfile
import time

sys.path.insert(0, str(Path(__file__).resolve().parent))
from tuna_c4_package import (  # noqa: E402
    ARCHIVE, HELPER, INPUTS, MANIFEST, SHA, BUFFER, PackageError,
    blob, check_manifest, describe, digest, git, unpack_package,
)

BIN = "rust/bin"
STAMP = "rust/.device-built"
RECEIPT = ".tuna-c4-installed.json"
RECOG = "openpilot/selfdrive/carrot/xiaoge/assets/recog"
EXTERNAL = (
    "openpilot/selfdrive/carrot/web/assets",
    "openpilot/selfdrive/carrot/xiaoge/assets",
    "panda/board/obj",
)
INTERNAL = ("cheddar", "popv2", "nd", "dtr6", "scarab")


def sync_dir(path):
    fd = os.open(path, os.O_RDONLY | os.O_DIRECTORY)
    try:
        os.fsync(fd)
    finally:
        os.close(fd)


def write_file(path, data, mode=0o644):
    temporary = path.with_name(path.name + ".new")
    with temporary.open("xb") as stream:
        stream.write(data)
        stream.flush()
        os.fchmod(stream.fileno(), mode)
        os.fsync(stream.fileno())
    temporary.replace(path)
    sync_dir(path.parent)


def write_json(path, record):
    write_file(path, json.dumps(record, sort_keys=True).encode() + b"\n")


def remove(path):
    if path.is_symlink() or path.is_file():
        path.unlink()
    elif path.is_dir():
        shutil.rmtree(path)


def exists(path):
    return path.exists() or path.is_symlink()


def checked_path(root, key):
    path = Path(key)
    if path.is_absolute() or not path.parts or ".." in path.parts or "\\" in key:
        raise PackageError(f"unsafe install path: {key!r}")
    parent = root
    for component in path.parts[:-1]:
        parent /= component
        if parent.is_symlink() or (parent.exists() and not parent.is_dir()):
            raise PackageError(f"unsafe install parent: {parent}")
    return root / path


def sync_move(src, dst):
    src.replace(dst)
    sync_dir(dst.parent)
    if src.parent != dst.parent:
        sync_dir(src.parent)


def valid_external(key):
    return any(key.startswith(prefix + "/") for prefix in EXTERNAL)


def recover(root, transaction):
    journal = transaction / "journal.json"
    if not journal.is_file():
        remove(transaction)
        return
    record = json.loads(journal.read_bytes())
    if not record["activated"]:
        for item in reversed(record["items"]):
            key = item["path"]
            if key not in (BIN, STAMP) and not valid_external(key):
                raise PackageError(f"invalid recovery path: {key}")
            target = checked_path(root, key)
            previous = checked_path(transaction / "backup", key)
            staged = checked_path(transaction / "new", key)
            if exists(previous):
                remove(target)
                sync_move(previous, target)
            elif not item["existed"] and not exists(staged):
                remove(target)
                sync_dir(target.parent)
    remove(transaction)
    sync_dir(transaction.parent)


def activate(root, transaction, keys):
    items = []
    for key in keys:
        target = checked_path(root, key)
        target.parent.mkdir(parents=True, exist_ok=True)
        previous = checked_path(transaction / "backup", key)
        previous.parent.mkdir(parents=True, exist_ok=True)
        items.append({"path": key, "existed": exists(target)})
    # Make the staged data and each parent directory durable before changing live paths.
    os.sync()
    journal = transaction / "journal.json"
    write_json(journal, {"activated": False, "items": items})
    for item in items:
        key = item["path"]
        target = checked_path(root, key)
        previous = checked_path(transaction / "backup", key)
        staged = checked_path(transaction / "new", key)
        if item["existed"]:
            sync_move(target, previous)
        sync_move(staged, target)
    write_json(journal, {"activated": True, "items": items})


def read_receipt(directory):
    try:
        record = json.loads((directory / RECEIPT).read_bytes())
        return record if isinstance(record, dict) else {}
    except (FileNotFoundError, ValueError, NotADirectoryError):
        return {}


def same_generation(directory, wanted, verify_hashes=False):
    if directory.is_symlink() or read_receipt(directory) != wanted:
        return False
    for name, entry in wanted["binaries"].items():
        path = directory / name
        try:
            info = path.lstat()
        except FileNotFoundError:
            return False
        if not stat.S_ISREG(info.st_mode) or info.st_size != entry["size"] or not info.st_mode & 0o111:
            return False
        if verify_hashes and describe(path) != entry:
            return False
    return True


def advance_clock(root, commit):
    floor = int(git(root, "show", "-s", "--format=%ct", commit).stdout)
    if time.time() < floor:
        subprocess.run(["sudo", "-n", "date", "-u", "-s", f"@{floor + 1}"], check=True)


def install_record(commit, data, manifest):
    return {
        "commit": commit, "source_commit": manifest["source_commit"],
        "manifest_sha256": digest(data), "binaries": manifest["binaries"],
    }


def download_release(archive, size, url):
    # The first legacy update runs before Wi-Fi and DNS necessarily come up.
    # A failed transfer is retried, but a bad digest is never accepted.
    subprocess.run([
        "curl", "--fail", "--silent", "--show-error", "--location",
        "--proto", "=https", "--proto-redir", "=https",
        "--retry", "12", "--retry-all-errors", "--retry-delay", "4", "--retry-max-time", "55",
        "--connect-timeout", "20", "--max-time", "600",
        "--max-filesize", str(size), "--output", str(archive), url,
    ], check=True, timeout=680)


def prepare(root, store, commit, data):
    advance_clock(root, commit)
    manifest = check_manifest(root, commit, data, fetch_source=True)
    pending = store / "pending"
    wanted = install_record(commit, data, manifest)
    if same_generation(pending, wanted, verify_hashes=True):
        return pending, wanted
    remove(pending)
    download = store / "download"
    remove(download)
    download.mkdir()
    size = manifest["archive"]["size"]
    needed = size + sum(entry["size"] for entry in manifest["binaries"].values())
    try:
        if shutil.disk_usage(store).free < needed:
            raise PackageError(f"insufficient space for the runtime archive and executables ({needed} bytes)")
        print(f"TUNA C4: downloading the release for {commit[:12]}", flush=True)
        archive = download / ARCHIVE
        download_release(archive, size, manifest["url"])
        print("TUNA C4: verifying the ARM64 package", flush=True)
        stage = download / "bin"
        stage.mkdir()
        unpack_package(archive, manifest, stage)
        write_json(stage / RECEIPT, wanted)
        sync_move(stage, pending)
    finally:
        remove(download)
    return pending, wanted


def unpack_assets(root, inputs, name, destination):
    entries = []
    for line in inputs.splitlines(keepends=True):
        match = re.fullmatch(rb"([0-9a-f]{64})  (" + name.encode() + rb"\.tar\.zst\.[0-9]{3})\n?", line)
        if match:
            entries.append((match[1].decode(), match[2].decode(), line))
    if not entries:
        if name == "assets":
            raise PackageError("the source commit has no runtime asset bundle")
        return None
    names = [item[1] for item in entries]
    if names != [f"{name}.tar.zst.{i:03}" for i in range(len(names))]:
        raise PackageError(f"non-contiguous or unordered {name} asset parts")
    stamp = digest(b"".join(item[2] for item in entries))
    installed = destination / BIN
    if name in INTERNAL:
        prefix = f"{BIN}/driving-models-{name}"
        expected = (destination / prefix,)
    elif name == "recog":
        prefix = RECOG
        expected = tuple(root / prefix / model for model in ("carrot_lane_v2.onnx", "carrot_obst_v3.onnx"))
    else:
        prefix = BIN
        expected = tuple(installed / entry for entry in ("lib", "driving-models", "driver-models", "radarcan-dbc"))
    marker = installed / f".{name}"
    if not marker.is_symlink() and marker.is_file() and marker.read_text().strip() == stamp and all(path.exists() for path in expected):
        return None
    files = []
    for sha, filename, _ in entries:
        path = root / "device-inputs" / filename
        if describe(path)["sha256"] != sha:
            raise PackageError(f"asset part failed SHA-256 verification: {filename}")
        files.append(str(path))
    print(f"TUNA C4: preparing {name}", flush=True)
    payload = destination.parent / f"assets-{name}"
    payload.mkdir()
    with subprocess.Popen(["cat", "--", *files], stdout=subprocess.PIPE) as source:
        with subprocess.Popen(["zstd", "-dc"], stdin=source.stdout, stdout=subprocess.PIPE) as decoded:
            source.stdout.close()
            with tarfile.open(fileobj=decoded.stdout, mode="r|") as tar:
                extract_assets(tar, payload, prefix, name == "assets")
            # Read through the zstd checksum even when tar finishes before the stream.
            while decoded.stdout.read(BUFFER):
                pass
            if decoded.wait() or source.wait():
                raise PackageError(f"could not decode {name} assets")
    if name == "assets":
        libraries = payload / BIN / "lib"
        for path in libraries.iterdir():
            if path.is_symlink():
                target = libraries / os.readlink(path)
                if target.is_symlink() or not target.is_file():
                    raise PackageError(f"invalid runtime library alias: {path.name}")
    return payload, marker, stamp


def extract_assets(tar, destination, prefix, base):
    for member in tar:
        key = member.name.removeprefix("./").rstrip("/")
        if member.isdir() and (key == "." or prefix.startswith(key + "/") or base and any(
            external == key or external.startswith(key + "/") for external in EXTERNAL
        )):
            continue
        allowed = key == prefix or key.startswith(prefix + "/") or base and valid_external(key)
        if not allowed or PurePosixPath(key).as_posix() != key:
            raise PackageError(f"unexpected asset path: {member.name}")
        path = checked_path(destination, key)
        if member.isdir():
            path.mkdir(parents=True, exist_ok=True)
            continue
        path.parent.mkdir(parents=True, exist_ok=True)
        if member.isreg():
            with tar.extractfile(member) as src, path.open("xb") as dst:
                shutil.copyfileobj(src, dst, BUFFER)
                os.fchmod(dst.fileno(), 0o755 if member.mode & 0o111 else 0o644)
        elif (
            base and member.issym() and path.parent == destination / BIN / "lib"
            and re.fullmatch(r"[a-zA-Z0-9][a-zA-Z0-9_.+-]*", member.linkname)
        ):
            path.symlink_to(member.linkname)
        else:
            raise PackageError(f"unsupported asset archive member: {member.name}")


def overlay(src, dst):
    if src.is_symlink() or not src.is_dir():
        src.replace(dst)
        return
    if dst.is_symlink() or (dst.exists() and not dst.is_dir()):
        raise PackageError(f"unsafe asset directory: {dst}")
    dst.mkdir(parents=True, exist_ok=True)
    for entry in src.iterdir():
        overlay(entry, dst / entry.name)


def check_launcher(directory):
    # Start the loader with the candidate libraries before changing the live runtime.
    env = {**os.environ, "LD_LIBRARY_PATH": str(directory / "lib")}
    subprocess.run([str(directory / "openpilot-launch"), "--help"], env=env, check=True, timeout=20)


def needs_asset(root, commit, stage_root, key):
    """Never downgrade tracked firmware. Only materialize exact Git LFS content."""
    target = checked_path(root, key)
    entry = git(root, "ls-tree", "-z", commit, "--", key).stdout
    if not entry:
        if key.startswith("panda/") and exists(target):
            return False
        return True
    oid = entry.split(b"\t", 1)[0].split()[2]
    source = blob(root, commit, key)
    if not source.startswith(b"version https://git-lfs.github.com/spec/v1\n"):
        # The assets archive includes older signed panda binaries. The
        # checkout is authoritative, even when the archive has a newer stamp.
        return False
    staged = checked_path(stage_root, key)
    incoming = describe(staged)
    expected = f'oid sha256:{incoming["sha256"]}\nsize {incoming["size"]}\n'.encode()
    if source.split(b"\n", 1)[1] != expected:
        raise PackageError(f"asset does not match the source LFS pointer: {key}")
    if exists(target):
        if describe(target) == incoming:
            return False
        if target.stat().st_size != len(source) or target.read_bytes() != source:
            raise PackageError(f"refusing to replace a locally changed asset: {key}")
    # git-lfs clean stats its path. A pointer in the old checkout is tiny
    # and can make it stop at the first 1024 bytes of an incoming model.
    if git(root, f"--work-tree={stage_root}", "hash-object", f"--path={key}", str(staged)).stdout.strip() != oid:
        raise PackageError(f"Git LFS clean filter unavailable for {key}")
    # Git can keep the tiny pointer's cached stat even after --refresh, so
    # status reports a phantom modification despite a clean content diff.
    # Invalidate just that stat by reusing the identical staged mode and oid.
    # Never stage a working file, touch user edits, or hide future changes.
    expected_entry = b"H 100644 " + oid + b" 0\t" + key.encode() + b"\0"
    if git(root, "ls-files", "-v", "--stage", "-z", "--", key).stdout != expected_entry:
        raise PackageError(f"unexpected index entry for LFS asset: {key}")
    git(root, "update-index", "--cacheinfo", f"100644,{oid.decode()},{key}")
    return True


def built_commit(root):
    try:
        return (root / STAMP).read_text().strip()
    except FileNotFoundError:
        return None


def install(root, store, transaction, commit, data):
    live = root / BIN
    wanted = install_record(commit, data, json.loads(data))
    if (
        built_commit(root) == commit and same_generation(live, wanted)
        and os.access(live / "openpilot-runtime-install", os.X_OK)
    ):
        return
    pending, wanted = prepare(root, store, commit, data)
    new = transaction / "new"
    staged = new / BIN
    staged.parent.mkdir(parents=True)
    if live.is_dir():
        if not live.resolve().is_relative_to(root / "rust"):
            raise PackageError("the existing runtime points outside rust/")
        shutil.copytree(live, staged, symlinks=True, copy_function=os.link)
    else:
        staged.mkdir()
    inputs = blob(root, commit, INPUTS)
    external = []
    for name in ("assets", *INTERNAL, "recog"):
        prepared = unpack_assets(root, inputs, name, new)
        if prepared is None:
            continue
        payload, marker, stamp = prepared
        if name in INTERNAL:
            remove(staged / f"driving-models-{name}")
        overlay(payload, new)
        write_file(marker, (stamp + "\n").encode())
    # Only the external files supplied by the bundle are replaced. Keep nearby source files.
    for prefix in EXTERNAL:
        subtree = new / prefix
        if subtree.is_dir():
            external.extend(
                str(path.relative_to(new)) for path in subtree.rglob("*")
                if path.is_file() and not path.is_relative_to(new / RECOG)
                and needs_asset(root, commit, new, str(path.relative_to(new)))
            )
    if (new / RECOG).is_dir():
        external.append(RECOG)
    descriptors = checked_path(staged, "usbgpu-assets/models")
    descriptors.mkdir(parents=True, exist_ok=True)
    if descriptors.is_symlink():
        raise PackageError("eGPU descriptor directory must not be a symlink")
    descriptors_data = git(root, "ls-tree", "-r", "-z", "--name-only", commit, "device-inputs/usbgpu-models").stdout
    for raw in descriptors_data.split(b"\0"):
        if raw:
            key = raw.decode()
            path = checked_path(descriptors, key.removeprefix("device-inputs/usbgpu-models/"))
            path.parent.mkdir(parents=True, exist_ok=True)
            write_file(path, blob(root, commit, key))
    dbc = checked_path(staged, "radarcan-dbc")
    if not dbc.is_dir() or dbc.is_symlink():
        raise PackageError("the runtime DBC directory is missing or unsafe")
    for raw in git(root, "ls-tree", "-z", "--name-only", f"{commit}:opendbc_repo/opendbc/dbc").stdout.split(b"\0"):
        if raw.endswith(b".dbc"):
            name = raw.decode()
            write_file(checked_path(dbc, name), blob(root, commit, f"opendbc_repo/opendbc/dbc/{name}"))
    for name in wanted["binaries"]:
        destination = staged / name
        if destination.is_symlink() or destination.is_file():
            destination.unlink()
        os.link(pending / name, destination)
    write_file(staged / "openpilot-runtime-install", blob(root, commit, HELPER), 0o755)
    # Keep the installed helper usable when another branch is checked out.
    tools = staged / ".tuna-tools"
    remove(tools)
    tools.mkdir()
    for name in ("tuna_c4_package.py", "tuna_c4_install.py"):
        write_file(tools / name, blob(root, commit, f"rust/tools/{name}"))
    write_json(staged / RECEIPT, wanted)
    if not same_generation(staged, wanted):
        raise PackageError("staged runtime does not match its release manifest")
    check_launcher(staged)
    # The native launcher reads this marker to identify the active runtime.
    write_file(new / STAMP, (commit + "\n").encode())
    if git(root, "rev-parse", "HEAD").stdout.strip() != commit.encode():
        raise PackageError("the checkout changed while preparing the runtime")
    activate(root, transaction, [*sorted(external), BIN, STAMP])
    recover(root, transaction)
    remove(pending)
    git(root, "update-index", "-q", "--refresh", check=False)
    print(f"TUNA C4: installed the verified runtime for {commit[:12]}", flush=True)


def restore_source(root, failed):
    live = root / BIN
    installed = read_receipt(live).get("commit") or built_commit(root)
    if (
        not isinstance(installed, str) or not SHA.fullmatch(installed)
        or installed == failed or not os.access(live / "openpilot-launch", os.X_OK)
    ):
        return False
    if git(root, "rev-parse", "HEAD").stdout.strip() != failed.encode():
        return False
    if git(root, "symbolic-ref", "--quiet", "HEAD", check=False).returncode:
        return False
    if git(root, "merge-base", "--is-ancestor", installed, failed, check=False).returncode:
        return False
    # --keep refuses overlapping local changes and preserves the current branch and upstream.
    git(root, "reset", "--keep", installed)
    print(f"TUNA C4: restored the checkout for the installed runtime {installed[:12]}", flush=True)
    return True


ERRORS = (OSError, ValueError, TypeError, KeyError, IndexError, EOFError, tarfile.TarError, subprocess.SubprocessError)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("command", choices=("prepare", "install"))
    parser.add_argument("--root", type=Path, required=True)
    parser.add_argument("--target", default="HEAD")
    args = parser.parse_args()
    root = args.root.resolve(strict=True)
    store = checked_path(root, "rust/.runtime-packages/tuna-c4")
    if store.is_symlink():
        raise PackageError("runtime package store must not be a symlink")
    store.mkdir(parents=True, exist_ok=True)
    transaction = store / "transaction"
    with (store / "lock").open("a") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        recover(root, transaction)
        remove(store / "download")
        commit = git(root, "rev-parse", "--verify", "--end-of-options", f"{args.target}^{{commit}}").stdout.decode().strip()
        if args.command == "prepare":
            prepare(root, store, commit, blob(root, commit, MANIFEST))
            return 0
        try:
            install(root, store, transaction, commit, blob(root, commit, MANIFEST))
        except ERRORS as error:
            print(f"TUNA C4 installation failed: {error}", file=sys.stderr)
            recover(root, transaction)
            if restore_source(root, commit):
                return 20
            raise
    return 0


if __name__ == "__main__":
    try:
        sys.exit(main())
    except ERRORS as error:
        print(f"TUNA C4 runtime: {error}", file=sys.stderr)
        sys.exit(1)
