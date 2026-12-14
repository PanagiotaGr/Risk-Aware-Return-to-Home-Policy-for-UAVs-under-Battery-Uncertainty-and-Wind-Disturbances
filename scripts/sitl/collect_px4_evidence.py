"""Archive native PX4 SITL logs after the experiment, including failed attempts."""

import argparse
import hashlib
import json
import os
import shutil
import subprocess
from pathlib import Path

MAX_BYTES = 256 * 1024 * 1024
MAX_FILES = 64
ULOG_MAGIC = b"ULog\x01\x12\x35"


def digest(path):
    result = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            result.update(chunk)
    return result.hexdigest()


def collect(rootfs, output, max_bytes=MAX_BYTES):
    """Copy bounded native log files without treating a log as a passed probe."""
    rootfs = rootfs.resolve()
    output.mkdir(parents=True, exist_ok=True)
    records = []
    skipped = []
    total = 0
    logs = sorted(
        p for p in (rootfs / "log").rglob("*.ulg") if p.is_file() and not p.is_symlink()
    )
    candidates = [
        rootfs / name
        for name in ("parameters.bson", "parameters_backup.bson")
        if (rootfs / name).is_file()
    ] + logs
    for source in candidates:
        relative = source.relative_to(rootfs)
        name = relative.as_posix()
        if source.is_symlink() or not source.resolve().is_relative_to(rootfs):
            skipped.append({"path": name, "reason": "external_or_symbolic_path"})
            continue
        size = source.stat().st_size
        if size == 0 or len(records) >= MAX_FILES or total + size > max_bytes:
            skipped.append({"path": name, "reason": "empty_or_archive_limit", "bytes": size})
            continue
        target = output / relative
        target.parent.mkdir(parents=True, exist_ok=True)
        shutil.copyfile(source, target)
        actual_size = target.stat().st_size
        if actual_size != size or total + actual_size > max_bytes:
            target.unlink()
            skipped.append({"path": name, "reason": "file_changed_during_copy"})
            continue
        record = {"path": name, "bytes": actual_size, "sha256": digest(target)}
        if target.suffix == ".ulg":
            with target.open("rb") as stream:
                record["ulog_header_valid"] = stream.read(len(ULOG_MAGIC)) == ULOG_MAGIC
        records.append(record)
        total += actual_size
    return {
        "scope": "Native PX4 SITL diagnostic logs; not a successful-flight certificate.",
        "files": records,
        "skipped": skipped,
        "total_bytes": total,
        "native_ulog_count": sum(r.get("ulog_header_valid", False) for r in records),
        "log_integrity": "SHA-256 of copied files; ULog header check is not full parse validation.",
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--px4-dir", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    if os.environ.get("GITHUB_ACTIONS") != "true":
        raise RuntimeError("Archive only disposable CI simulator logs")
    report = collect(args.px4_dir / "build/px4_sitl_default/rootfs", args.output)
    if args.px4_dir.is_dir():
        result = subprocess.run(
            ["git", "-C", str(args.px4_dir), "rev-parse", "HEAD"],
            capture_output=True,
            text=True,
            check=False,
        )
        report["px4_revision"] = result.stdout.strip() if result.returncode == 0 else None
    report["github_run_id"] = os.environ.get("GITHUB_RUN_ID")
    report["github_sha"] = os.environ.get("GITHUB_SHA")
    (args.output / "native-evidence.json").write_text(json.dumps(report, indent=2) + "\n")
    print(json.dumps(report, indent=2))


if __name__ == "__main__":
    main()
