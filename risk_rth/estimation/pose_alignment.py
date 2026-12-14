"""Offline rigid registration of explicitly synchronized 3-D pose pairs."""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class Alignment:
    rotation: np.ndarray
    translation: np.ndarray
    fit_rmse_m: float

    def transform(self, points: np.ndarray) -> np.ndarray:
        return np.asarray(points, dtype=float) @ self.rotation.T + self.translation


def _pairs(source: np.ndarray, reference: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    a, b = np.asarray(source, dtype=float), np.asarray(reference, dtype=float)
    if a.ndim != 2 or a.shape[1] != 3 or a.shape != b.shape or len(a) < 3:
        raise ValueError("at least three matching 3D pairs are required")
    if not np.all(np.isfinite(a)) or not np.all(np.isfinite(b)):
        raise ValueError("pose pairs must be finite")
    return a, b


def fit_alignment(source: np.ndarray, reference: np.ndarray) -> Alignment:
    """Fit a proper SE(3) transform; no similarity-scale correction."""
    a, b = _pairs(source, reference)
    ac, bc = a.mean(axis=0), b.mean(axis=0)
    centered_a, centered_b = a - ac, b - bc
    if min(np.linalg.matrix_rank(centered_a), np.linalg.matrix_rank(centered_b)) < 2:
        raise ValueError("collinear or stationary samples cannot identify rotation")
    u, _, vt = np.linalg.svd(centered_a.T @ centered_b)
    correction = np.eye(3)
    correction[-1, -1] = np.sign(np.linalg.det(vt.T @ u.T))
    rotation = vt.T @ correction @ u.T
    translation = bc - rotation @ ac
    errors = a @ rotation.T + translation - b
    return Alignment(rotation, translation, float(np.sqrt(np.mean(np.sum(errors**2, axis=1)))))


def heldout_metrics(
    alignment: Alignment, source: np.ndarray, reference: np.ndarray
) -> dict[str, float]:
    """Report translational ATE and one-sample relative displacement error."""
    a, b = _pairs(source, reference)
    aligned = alignment.transform(a)
    absolute = np.linalg.norm(aligned - b, axis=1)
    relative = np.linalg.norm(np.diff(aligned, axis=0) - np.diff(b, axis=0), axis=1)
    return {
        "ate_rmse_m": float(np.sqrt(np.mean(absolute**2))),
        "ate_max_m": float(absolute.max()),
        "relative_displacement_rmse_m": float(np.sqrt(np.mean(relative**2))),
    }
