#!/usr/bin/env python3

from __future__ import annotations

import argparse
from pathlib import Path

import numpy as np

from pf_utils import (
    compute_distance_field,
    compute_likelihood_field,
    load_map_arrays,
    save_float_image,
    save_metric_map_preview,
)


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Generate metric-map and likelihood-field images from a saved ROS map.yaml file."
    )
    parser.add_argument("--map-yaml", required=True, help="Path to the saved map YAML file.")
    parser.add_argument(
        "--output-dir",
        default="doc/results",
        help="Directory where images and arrays will be written.",
    )
    parser.add_argument(
        "--sigma-hit",
        type=float,
        default=0.20,
        help="Gaussian sigma used to convert distances into sensor likelihoods in meters.",
    )
    parser.add_argument(
        "--unknown-free",
        action="store_true",
        help="Treat unknown cells as free instead of occupied when generating the field.",
    )
    return parser.parse_args()


def main() -> None:
    args = parse_args()
    output_dir = Path(args.output_dir).expanduser().resolve()
    output_dir.mkdir(parents=True, exist_ok=True)

    spec, _gray, occupied, unknown = load_map_arrays(
        args.map_yaml,
        treat_unknown_as_occupied=not args.unknown_free,
    )

    distance_field = compute_distance_field(occupied, spec.resolution)
    likelihood_field = compute_likelihood_field(distance_field, args.sigma_hit)

    save_metric_map_preview(occupied, unknown, output_dir / "metric_map.png")
    save_float_image(distance_field, output_dir / "distance_field.png", cmap="inferno", invert=True)
    save_float_image(likelihood_field, output_dir / "likelihood_field.png", cmap="viridis")

    np.save(output_dir / "distance_field.npy", distance_field)
    np.save(output_dir / "likelihood_field.npy", likelihood_field)

    print(f"Saved metric map preview: {output_dir / 'metric_map.png'}")
    print(f"Saved distance field image: {output_dir / 'distance_field.png'}")
    print(f"Saved likelihood field image: {output_dir / 'likelihood_field.png'}")
    print(f"Saved distance field array: {output_dir / 'distance_field.npy'}")
    print(f"Saved likelihood field array: {output_dir / 'likelihood_field.npy'}")
    print(
        "Map summary: "
        f"resolution={spec.resolution:.4f}m, size={spec.width}x{spec.height}, "
        f"occupied_cells={int(occupied.sum())}"
    )


if __name__ == "__main__":
    main()