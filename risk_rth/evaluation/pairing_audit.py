"""Audit policy pairing without equating matching seeds with matching truth."""

from collections.abc import Iterable, Mapping, Sequence
from hashlib import sha256
from pathlib import Path


def truth_file_digest(path: Path) -> str:
    """Hash a frozen exogenous truth artifact, not policy-dependent telemetry."""
    digest = sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def audit_pairs(
    rows: Iterable[Mapping[str, object]], policies: Sequence[str]
) -> dict:
    """Check trial completeness and explicitly recorded exogenous truth hashes.

    Matching valid hash strings are provenance evidence only; this does not
    verify that a simulator actually consumed the corresponding truth artifact.
    """
    if not policies or len(set(policies)) != len(policies):
        raise ValueError("Expected unique policies")
    expected = set(policies)
    groups: dict[tuple[str, str], dict[str, object]] = {}
    duplicates = []
    for row in rows:
        scenario = str(row["scenario"])
        seed = str(row["seed"])
        policy = str(row["policy"])
        if policy not in expected:
            raise ValueError(f"Unexpected policy: {policy}")
        key = (scenario, seed)
        group = groups.setdefault(key, {})
        if policy in group:
            duplicates.append((scenario, seed, policy))
        group[policy] = row.get("truth_sha256")
    missing = []
    unverified = []
    mismatched = []
    for key, group in sorted(groups.items()):
        absent = sorted(expected - set(group))
        if absent:
            missing.append((*key, absent))
        digests = list(group.values())
        if any(
            not isinstance(value, str)
            or len(value) != 64
            or any(c not in "0123456789abcdef" for c in value)
            for value in digests
        ):
            unverified.append(key)
        elif len(set(digests)) != 1:
            mismatched.append(key)
    return {
        "scenario_seed_pairs": len(groups),
        "duplicates": duplicates,
        "missing": missing,
        "truth_unverified": unverified,
        "truth_mismatched": mismatched,
        "complete_matching_hashes": bool(groups)
        and not (duplicates or missing or unverified or mismatched),
    }
