"""Offline translational SLAM metrics for trajectories in a common frame."""

import numpy as np


def trajectory_metrics(reference, estimate, max_gap_s=0.1, delta_s=1.0):
    """Compare arrays of [timestamp, x, y, z] in a verified common frame.

    Interpolate reference positions only within supported time intervals.
    No spatial alignment, extrapolation or rotational RPE is performed.
    """
    ref = np.asarray(reference, dtype=float)
    est = np.asarray(estimate, dtype=float)
    for data in (ref, est):
        if data.ndim != 2 or data.shape[1] != 4 or len(data) < 2:
            raise ValueError("expected at least two timestamped 3D positions")
        if not np.isfinite(data).all() or np.any(np.diff(data[:, 0]) <= 0):
            raise ValueError("timestamps must be strictly increasing and data finite")
    if not np.isfinite([max_gap_s, delta_s]).all() or min(max_gap_s, delta_s) <= 0:
        raise ValueError("time parameters must be finite and positive")
    t = est[:, 0]
    right = np.searchsorted(ref[:, 0], t)
    hi = np.clip(right, 1, len(ref) - 1)
    lo = hi - 1
    exact = ref[np.minimum(right, len(ref) - 1), 0] == t
    valid = (t >= ref[0, 0]) & (t <= ref[-1, 0])
    valid &= exact | ((ref[hi, 0] - ref[lo, 0]) <= max_gap_s)
    t = t[valid]
    if len(t) < 2:
        raise ValueError("insufficient synchronized samples")
    truth = np.column_stack([np.interp(t, ref[:, 0], ref[:, j]) for j in (1, 2, 3)])
    error = est[valid, 1:] - truth
    ate = np.linalg.norm(error, axis=1)
    relative = []
    for i, stamp in enumerate(t):
        j = np.searchsorted(t, stamp + delta_s)
        if j < len(t) and t[j] - stamp <= delta_s + max_gap_s:
            relative.append(float(np.linalg.norm(error[j] - error[i])))
    return {
        "matched_samples": len(t),
        "coverage": float(len(t) / len(est)),
        "ate_rmse_m": float(np.sqrt(np.mean(ate**2))),
        "translation_rpe_rmse_m": (
            float(np.sqrt(np.mean(np.square(relative)))) if relative else None
        ),
        "rpe_pairs": len(relative),
        "rpe_interval_s": delta_s,
    }
