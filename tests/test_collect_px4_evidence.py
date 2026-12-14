import hashlib

from scripts.sitl.collect_px4_evidence import ULOG_MAGIC, collect


def test_native_log_and_parameters_are_copied_with_hashes(tmp_path):
    root = tmp_path / "rootfs"
    native = root / "log" / "2026-12-14" / "test.ulg"
    native.parent.mkdir(parents=True)
    sample = ULOG_MAGIC + b"\x00" * 20
    native.write_bytes(sample)
    (root / "parameters.bson").write_bytes(b"test parameters")
    output = tmp_path / "evidence"
    report = collect(root, output)
    assert report["native_ulog_count"] == 1
    assert (output / "log/2026-12-14/test.ulg").read_bytes() == sample
    assert (output / "parameters.bson").read_bytes() == b"test parameters"
    row = next(r for r in report["files"] if r["path"].endswith(".ulg"))
    assert row["sha256"] == hashlib.sha256(sample).hexdigest()


def test_missing_log_and_size_limit_are_explicit(tmp_path):
    root = tmp_path / "rootfs"
    assert collect(root, tmp_path / "empty")["native_ulog_count"] == 0
    (root / "log").mkdir(parents=True)
    (root / "log/test.ulg").write_bytes(ULOG_MAGIC + b"\x00" * 20)
    report = collect(root, tmp_path / "limited", max_bytes=4)
    assert report["native_ulog_count"] == 0
    assert report["skipped"][0]["reason"] == "empty_or_archive_limit"


def test_invalid_header_is_not_counted_as_native_log(tmp_path):
    root = tmp_path / "rootfs"
    (root / "log").mkdir(parents=True)
    (root / "log/test.ulg").write_bytes(b"not a ULog")
    report = collect(root, tmp_path / "evidence")
    assert report["native_ulog_count"] == 0
    assert report["files"][0]["ulog_header_valid"] is False
