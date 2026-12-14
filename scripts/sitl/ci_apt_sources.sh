#!/usr/bin/env bash
# The hosted Noble image includes a Microsoft product feed unrelated to ROS.
# A confirmed HTTP 403 on this feed prevents apt update before ROS installation.
# Disable only that feed on disposable GitHub runners; keep signature checks.
set -euo pipefail
[[ "${GITHUB_ACTIONS:-}" == true && "${RUNNER_ENVIRONMENT:-}" == github-hosted ]] || {
  echo "This workaround is restricted to GitHub-hosted CI runners." >&2
  exit 2
}
sudo python3 - <<'PY'
from pathlib import Path
import re

target = "https://packages.microsoft.com/ubuntu/24.04/prod"
root = Path("/etc/apt")
for path in [root / "sources.list", *sorted((root / "sources.list.d").glob("*.list")),
             *sorted((root / "sources.list.d").glob("*.sources"))]:
    if not path.is_file():
        continue
    before = path.read_text()
    if path.suffix == ".sources":
        parts = re.split(r"(\n[ \t]*\n)", before)
        for index in range(0, len(parts), 2):
            stanza = parts[index]
            match = re.search(r"^URIs:\s*([^\n]+)", stanza, re.MULTILINE)
            if match is None:
                continue
            uris = match.group(1).split()
            remaining = [uri for uri in uris if uri.rstrip("/") != target]
            if remaining == uris:
                continue
            if remaining:
                parts[index] = stanza[:match.start(1)] + " ".join(remaining) + stanza[match.end(1):]
            else:
                stanza = re.sub(r"^Enabled:.*$", "Enabled: no", stanza, flags=re.MULTILINE)
                if not re.search(r"^Enabled:", stanza, re.MULTILINE):
                    stanza = "Enabled: no\n" + stanza
                parts[index] = stanza
        after = "".join(parts)
    else:
        after = "".join(
            "# CI disabled unrelated Microsoft feed: " + line
            if re.match(r"^\s*deb(?:-src)?\s", line) and target in line.split()
            else line
            for line in before.splitlines(keepends=True)
        )
    if before != after:
        path.write_text(after)
        print(f"Disabled unrelated Microsoft Noble feed in {path}")
PY
