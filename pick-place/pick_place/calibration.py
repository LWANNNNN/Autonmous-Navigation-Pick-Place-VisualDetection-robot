"""Fit and independently validate a rigid extrinsic from measured 3D point pairs."""

import argparse
import json
from pathlib import Path
import numpy as np

from .geometry import fit_rigid_points, Transform


def calibrate(data):
    matrix, training = fit_rigid_points(data["source_points"], data["destination_points"])
    transform = Transform(data["parent_frame"], data["child_frame"], matrix)
    source = np.asarray(data["validation_source_points"], dtype=float)
    destination = np.asarray(data["validation_destination_points"], dtype=float)
    if source.shape != destination.shape or source.ndim != 2 or source.shape[1] != 3 or len(source) < 3 or not np.isfinite(source).all() or not np.isfinite(destination).all():
        raise ValueError("Independent validation needs at least three finite point pairs")
    error = np.linalg.norm((matrix[:3, :3] @ source.T).T+matrix[:3, 3]-destination, axis=1)
    threshold = float(data["max_validation_error_m"])
    if not np.isfinite(threshold) or threshold <= 0:
        raise ValueError("Invalid acceptance threshold")
    return {"parent_frame": transform.parent, "child_frame": transform.child, "matrix": matrix.tolist(),
            "training_rms_m": float(np.sqrt(np.mean(training**2))), "validation_errors_m": error.tolist(),
            "validation_max_m": float(error.max()), "validation_passed": bool(error.max() <= threshold),
            "hardware_verified": False, "note": "Numerical fit only. Independently measured inputs and mounting stability must be verified."}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("input", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    result = calibrate(json.loads(args.input.read_text(encoding="utf-8")))
    with args.output.open("x", encoding="utf-8") as stream:
        json.dump(result, stream, indent=2)
    print(f"Validation passed: {result['validation_passed']}; max error={result['validation_max_m']:.6f} m")
    return 0 if result["validation_passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
