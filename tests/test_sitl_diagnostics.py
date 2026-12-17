from scripts.sitl.print_diagnostics import excerpts


def test_diagnostics_preserve_latest_relevant_lines(tmp_path):
    path = tmp_path / "ros2.log"
    path.write_text("unrelated\nStartup blocked: preflight=False\nBattery validity transition\n")
    assert excerpts(path, 1) == ["Battery validity transition"]


def test_no_matching_lines_uses_bounded_tail(tmp_path):
    path = tmp_path / "probe.log"
    path.write_text("one\ntwo\nthree\n")
    assert excerpts(path, 2) == ["two", "three"]
