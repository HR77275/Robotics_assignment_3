#!/usr/bin/env python3

from __future__ import annotations

import math
from dataclasses import dataclass
from pathlib import Path
from typing import Iterable

import matplotlib.pyplot as plt
import numpy as np
import yaml
from PIL import Image
from scipy.ndimage import distance_transform_edt


@dataclass(frozen=True)
class MapSpec:
    image_path: Path
    resolution: float
    origin: tuple[float, float, float]
    occupied_thresh: float
    free_thresh: float
    negate: bool
    width: int
    height: int


def normalize_angle(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def quaternion_from_yaw(yaw: float) -> tuple[float, float, float, float]:
    return (0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0))


def yaw_from_quaternion(quaternion) -> float:
    x = quaternion.x
    y = quaternion.y
    z = quaternion.z
    w = quaternion.w
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(siny_cosp, cosy_cosp)


def pose_from_odom(msg) -> np.ndarray:
    pose = msg.pose.pose
    return np.array([
        float(pose.position.x),
        float(pose.position.y),
        yaw_from_quaternion(pose.orientation),
    ])


def load_map_spec(map_yaml_path: str | Path) -> MapSpec:
    map_yaml = Path(map_yaml_path).expanduser().resolve()
    with map_yaml.open("r", encoding="utf-8") as stream:
        data = yaml.safe_load(stream)

    image_path = (map_yaml.parent / data["image"]).resolve()
    image = Image.open(image_path).convert("L")
    width, height = image.size
    image.close()

    return MapSpec(
        image_path=image_path,
        resolution=float(data["resolution"]),
        origin=tuple(float(v) for v in data["origin"]),
        occupied_thresh=float(data.get("occupied_thresh", 0.65)),
        free_thresh=float(data.get("free_thresh", 0.196)),
        negate=bool(data.get("negate", 0)),
        width=width,
        height=height,
    )


def occupancy_probability(gray_image: np.ndarray, negate: bool) -> np.ndarray:
    gray = gray_image.astype(np.float32)
    if negate:
        return gray / 255.0
    return (255.0 - gray) / 255.0


def load_map_arrays(
    map_yaml_path: str | Path,
    treat_unknown_as_occupied: bool = True,
) -> tuple[MapSpec, np.ndarray, np.ndarray, np.ndarray]:
    spec = load_map_spec(map_yaml_path)
    gray = np.asarray(Image.open(spec.image_path).convert("L"), dtype=np.uint8)
    occ_prob = occupancy_probability(gray, spec.negate)

    occupied = occ_prob >= spec.occupied_thresh
    unknown = (occ_prob > spec.free_thresh) & (occ_prob < spec.occupied_thresh)
    if treat_unknown_as_occupied:
        occupied = occupied | unknown

    return spec, gray, occupied, unknown


def compute_distance_field(occupied_mask: np.ndarray, resolution: float) -> np.ndarray:
    return distance_transform_edt(~occupied_mask) * resolution


def compute_likelihood_field(distance_field: np.ndarray, sigma_hit: float) -> np.ndarray:
    sigma = max(float(sigma_hit), 1e-6)
    return np.exp(-0.5 * np.square(distance_field / sigma))


def save_float_image(
    values: np.ndarray,
    output_path: str | Path,
    cmap: str = "viridis",
    invert: bool = False,
) -> None:
    output = Path(output_path)
    output.parent.mkdir(parents=True, exist_ok=True)

    field = np.asarray(values, dtype=np.float32)
    vmin = float(np.nanmin(field))
    vmax = float(np.nanmax(field))
    if math.isclose(vmin, vmax):
        normalized = np.zeros_like(field, dtype=np.float32)
    else:
        normalized = (field - vmin) / (vmax - vmin)

    if invert:
        normalized = 1.0 - normalized

    plt.imsave(output, normalized, cmap=cmap)


def save_metric_map_preview(
    occupied_mask: np.ndarray,
    unknown_mask: np.ndarray,
    output_path: str | Path,
) -> None:
    preview = np.full(occupied_mask.shape, 255, dtype=np.uint8)
    preview[unknown_mask] = 160
    preview[occupied_mask] = 0
    Image.fromarray(preview, mode="L").save(output_path)


def world_to_map(x: float, y: float, spec: MapSpec) -> tuple[int, int] | None:
    mx = int(math.floor((x - spec.origin[0]) / spec.resolution))
    my = int(math.floor((y - spec.origin[1]) / spec.resolution))
    if mx < 0 or my < 0 or mx >= spec.width or my >= spec.height:
        return None
    row = spec.height - 1 - my
    col = mx
    return row, col


def score_scan_pose(
    distance_field: np.ndarray,
    spec: MapSpec,
    ranges: Iterable[float],
    angle_min: float,
    angle_increment: float,
    range_min: float,
    range_max: float,
    pose_xytheta: tuple[float, float, float],
    beam_stride: int = 8,
    sigma_hit: float = 0.20,
) -> float:
    x, y, yaw = pose_xytheta
    weights: list[float] = []
    ranges_array = np.asarray(list(ranges), dtype=np.float32)

    for beam_idx in range(0, len(ranges_array), max(1, beam_stride)):
        beam_range = float(ranges_array[beam_idx])
        if not np.isfinite(beam_range) or beam_range < range_min or beam_range > range_max:
            continue

        beam_angle = yaw + angle_min + beam_idx * angle_increment
        hit_x = x + beam_range * math.cos(beam_angle)
        hit_y = y + beam_range * math.sin(beam_angle)
        map_index = world_to_map(hit_x, hit_y, spec)
        if map_index is None:
            continue

        distance = float(distance_field[map_index])
        weights.append(math.exp(-0.5 * (distance / max(sigma_hit, 1e-6)) ** 2))

    if not weights:
        return 0.0
    return float(np.mean(weights))