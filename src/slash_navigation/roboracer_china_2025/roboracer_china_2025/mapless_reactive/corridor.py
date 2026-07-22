# Copyright 2026 jetson
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Local boundary cue with a gap-following fallback."""

from dataclasses import dataclass
import math

import numpy as np


@dataclass
class DirectionHint:
    heading: float
    corridor_confidence: float
    mode: str


def _segments(points, hit_mask, angles, fov_rad):
    usable = (hit_mask & (np.abs(angles) <= fov_rad) &
              (points[:, 0] > -0.10))
    indices = np.flatnonzero(usable)
    if indices.size == 0:
        return []
    pairs = points[indices]
    delta = np.diff(pairs, axis=0)
    distance = np.hypot(delta[:, 0], delta[:, 1])
    radial = np.hypot(pairs[:, 0], pairs[:, 1])
    near_radial = np.minimum(radial[:-1], radial[1:])
    limits = np.maximum(0.16, 0.08 * near_radial)
    breaks = np.flatnonzero(
        (np.diff(indices) > 3) | (distance > limits)) + 1
    groups = np.split(indices, breaks)
    return [group for group in groups if group.size >= 6]


def _select_boundary(points, groups, side):
    best = None
    best_score = -math.inf
    for group in groups:
        # A wall across the far end can connect the left and right boundaries
        # into one LaserScan segment.  Select the requested half before using
        # lateral statistics so a symmetric corridor does not cancel to y=0.
        line = points[group]
        line = line[side * line[:, 1] > 0.08]
        if line.shape[0] < 6:
            continue
        median_y = float(np.median(line[:, 1]))
        x_span = float(np.ptp(line[:, 0]))
        if x_span < 0.45:
            continue
        score = x_span + 0.01 * line.shape[0] - 0.08 * abs(median_y)
        if score > best_score:
            best = line
            best_score = score
    return best


def _fit_boundary(line):
    if line is None:
        return None
    order = np.argsort(line[:, 0])
    ordered = line[order]
    # Remove repeated x values before polynomial fitting.
    x, unique = np.unique(np.round(ordered[:, 0], 3), return_index=True)
    y = ordered[unique, 1]
    if x.size < 4 or float(np.ptp(x)) < 0.45:
        return None
    degree = 2 if x.size >= 9 else 1
    try:
        coefficients = np.polyfit(x, y, degree)
    except (ValueError, np.linalg.LinAlgError):
        return None
    return coefficients, float(np.min(x)), float(np.max(x))


def _corridor_heading(points, hit_mask, angles, fov_rad):
    groups = _segments(points, hit_mask, angles, fov_rad)
    left = _fit_boundary(_select_boundary(points, groups, 1.0))
    right = _fit_boundary(_select_boundary(points, groups, -1.0))
    if left is None or right is None:
        return 0.0, 0.0
    left_poly, left_min, left_max = left
    right_poly, right_min, right_max = right
    start = max(0.20, left_min, right_min)
    end = min(left_max, right_max, 2.0)
    if end - start < 0.40:
        return 0.0, 0.0
    sample_x = np.linspace(start, end, 8)
    left_y = np.polyval(left_poly, sample_x)
    right_y = np.polyval(right_poly, sample_x)
    widths = left_y - right_y
    plausible = (widths > 0.45) & (widths < 3.50)
    if np.count_nonzero(plausible) < 6:
        return 0.0, 0.0
    width_std = float(np.std(widths[plausible]))
    coverage = min(1.0, (end - start) / 1.50)
    consistency = max(0.0, 1.0 - width_std / 0.60)
    confidence = float(np.clip(coverage * consistency, 0.0, 1.0))
    lookahead = min(end, 1.20)
    centre_y = 0.5 * (float(np.polyval(left_poly, lookahead)) +
                      float(np.polyval(right_poly, lookahead)))
    heading = math.atan2(centre_y, max(lookahead, 0.20))
    return float(np.clip(heading, -1.35, 1.35)), confidence


def _gap_heading(angles, ranges, previous_heading, fov_rad,
                 minimum_range=0.55):
    usable_indices = np.flatnonzero(np.abs(angles) <= fov_rad)
    if usable_indices.size == 0:
        return 0.0
    local_ranges = ranges[usable_indices]
    free = local_ranges >= minimum_range
    padded = np.concatenate(([False], free, [False])).astype(np.int8)
    changes = np.diff(padded)
    starts = np.flatnonzero(changes == 1)
    stops = np.flatnonzero(changes == -1)
    best_score = -math.inf
    best_heading = 0.0
    for start, stop in zip(starts, stops):
        if stop - start < 3:
            continue
        segment = local_ranges[start:stop]
        window = min(31, segment.size)
        kernel = np.ones(window, dtype=np.float64) / window
        smoothed = np.convolve(segment, kernel, mode='same')
        target = int(np.argmax(smoothed)) + start
        heading = float(angles[usable_indices[target]])
        angular_width = abs(float(
            angles[usable_indices[stop - 1]] -
            angles[usable_indices[start]]))
        depth = float(np.percentile(segment, 70))
        continuity = 0.5 * (1.0 + math.cos(heading - previous_heading))
        forward = 0.5 * (1.0 + math.cos(heading))
        score = (0.45 * min(1.0, angular_width / 1.5) +
                 0.30 * min(1.0, depth / 2.5) +
                 0.15 * continuity + 0.10 * forward)
        if score > best_score:
            best_score = score
            best_heading = heading
    return float(np.clip(best_heading, -1.35, 1.35))


def direction_hint(points, hit_mask, angles, ranges,
                   previous_heading=0.0, fov_rad=2.0944):
    corridor_heading, confidence = _corridor_heading(
        points, hit_mask, angles, fov_rad)
    gap_heading = _gap_heading(
        angles, ranges, previous_heading, fov_rad)
    heading = confidence * corridor_heading + (1.0 - confidence) * gap_heading
    mode = 'corridor' if confidence >= 0.55 else 'reactive'
    return DirectionHint(
        heading=float(np.clip(heading, -1.35, 1.35)),
        corridor_confidence=confidence, mode=mode)
