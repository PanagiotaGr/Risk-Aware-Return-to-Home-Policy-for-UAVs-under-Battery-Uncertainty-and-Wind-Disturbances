from risk_rth.evaluation.pairing_audit import audit_pairs, truth_file_digest


def test_audit_matching_and_missing(tmp_path):
    p = tmp_path / "truth"
    p.write_bytes(b"frozen scenario")
    digest = truth_file_digest(p)
    a = {"scenario": "wind", "seed": 1, "policy": "a", "truth_sha256": digest}
    b = dict(a, policy="b")
    assert audit_pairs([a, b], ["a", "b"])["complete_matching_hashes"]
    assert audit_pairs([a], ["a", "b"])["missing"]
    assert audit_pairs([a, b, b], ["a", "b"])["duplicates"]
    assert audit_pairs([a, dict(b, truth_sha256="0" * 64)], ["a", "b"])["truth_mismatched"]
    assert audit_pairs([a, dict(b, truth_sha256=None)], ["a", "b"])["truth_unverified"]
    assert not audit_pairs([], ["a", "b"])["complete_matching_hashes"]
