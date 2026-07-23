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
    corridor_heading: float = 0.0
    gap_heading: float = 0.0
    single_boundary: bool = False
    arbitration: str = 'blend'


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


def _boundary_tangent(boundary, lookahead=1.0):
    if boundary is None:
        return None
    polynomial, minimum_x, maximum_x = boundary
    sample_x = float(np.clip(lookahead, minimum_x, maximum_x))
    derivative = np.polyder(polynomial)
    return math.atan(float(np.polyval(derivative, sample_x)))


def _offset_boundary_heading(boundary, side, nominal_half_width,
                             lookahead=1.0):
    """Aim along a wall shifted inward by the nominal corridor half-width."""
    if boundary is None:
        return None
    polynomial, minimum_x, maximum_x = boundary
    sample_x = float(np.clip(lookahead, minimum_x, maximum_x))
    wall_y = float(np.polyval(polynomial, sample_x))
    centre_y = wall_y - float(side) * float(nominal_half_width)
    return math.atan2(centre_y, max(sample_x, 0.20))


def _corridor_cue(points, hit_mask, angles, fov_rad,
                  nominal_half_width=0.90):
    """Return tangent cue, confidence, provenance and offset-wall cue."""
    groups = _segments(points, hit_mask, angles, fov_rad)
    left = _fit_boundary(_select_boundary(points, groups, 1.0))
    right = _fit_boundary(_select_boundary(points, groups, -1.0))
    if left is None or right is None:
        boundary = left if left is not None else right
        side = 1.0 if left is not None else -1.0
        tangent = _boundary_tangent(boundary)
        offset_heading = _offset_boundary_heading(
            boundary, side, nominal_half_width)
        if tangent is None or offset_heading is None:
            return 0.0, 0.0, False, 0.0
        _, minimum_x, maximum_x = boundary
        # One visible wall is a directional cue without pretending its
        # unknown opposite wall provides a corridor centre.
        coverage = min(1.0, max(0.0, maximum_x - minimum_x) / 1.50)
        return (float(np.clip(tangent, -1.35, 1.35)),
                0.40 * coverage, True,
                float(np.clip(offset_heading, -1.35, 1.35)))
    left_poly, left_min, left_max = left
    right_poly, right_min, right_max = right
    start = max(0.20, left_min, right_min)
    end = min(left_max, right_max, 2.0)
    if end - start < 0.40:
        tangents = [_boundary_tangent(left), _boundary_tangent(right)]
        tangents = [value for value in tangents if value is not None]
        if not tangents:
            return 0.0, 0.0, False, 0.0
        tangent = math.atan2(
            sum(math.sin(value) for value in tangents),
            sum(math.cos(value) for value in tangents))
        coverage = min(1.0, max(0.0, end - start + 0.40) / 1.50)
        heading = float(np.clip(tangent, -1.35, 1.35))
        return heading, 0.45 * coverage, False, heading
    sample_x = np.linspace(start, end, 8)
    left_y = np.polyval(left_poly, sample_x)
    right_y = np.polyval(right_poly, sample_x)
    widths = left_y - right_y
    plausible = (widths > 0.45) & (widths < 3.50)
    if np.count_nonzero(plausible) < 6:
        tangents = [_boundary_tangent(left), _boundary_tangent(right)]
        tangent = math.atan2(
            sum(math.sin(value) for value in tangents),
            sum(math.cos(value) for value in tangents))
        coverage = min(1.0, (end - start) / 1.50)
        heading = float(np.clip(tangent, -1.35, 1.35))
        return heading, 0.45 * coverage, False, heading
    width_std = float(np.std(widths[plausible]))
    coverage = min(1.0, (end - start) / 1.50)
    consistency = max(0.0, 1.0 - width_std / 0.60)
    confidence = float(np.clip(coverage * consistency, 0.0, 1.0))
    lookahead = min(end, 1.20)
    centre_y = 0.5 * (float(np.polyval(left_poly, lookahead)) +
                      float(np.polyval(right_poly, lookahead)))
    heading = math.atan2(centre_y, max(lookahead, 0.20))
    heading = float(np.clip(heading, -1.35, 1.35))
    return heading, confidence, False, heading


def _corridor_heading(points, hit_mask, angles, fov_rad,
                      nominal_half_width=0.90):
    """Backward-compatible two-value corridor cue interface."""
    heading, confidence, _, _ = _corridor_cue(
        points, hit_mask, angles, fov_rad, nominal_half_width)
    return heading, confidence


def _gap_heading(angles, ranges, previous_heading, fov_rad,
                 minimum_range=0.55):
    usable_indices = np.flatnonzero(np.abs(angles) <= abs(float(fov_rad)))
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
        segment_angles = angles[usable_indices[start:stop]]
        # A single deepest beam is unstable in a narrow corridor: scan noise
        # can move the argmax from one wall to the other.  Aim at the weighted
        # centre of the whole connected opening instead.  A mild forward
        # factor retains legitimate near-side hairpin openings without letting
        # the rear edge of the 240-degree scan dominate.
        depth_weight = np.maximum(segment - minimum_range, 0.0) ** 2
        forward_weight = (
            0.25 + 0.75 * np.maximum(np.cos(segment_angles), 0.0))
        weights = depth_weight * forward_weight
        vector_x = float(np.sum(weights * np.cos(segment_angles)))
        vector_y = float(np.sum(weights * np.sin(segment_angles)))
        if math.hypot(vector_x, vector_y) <= 1.0e-9:
            heading = float(np.mean(segment_angles))
        else:
            heading = math.atan2(vector_y, vector_x)
        angular_width = abs(float(
            angles[usable_indices[stop - 1]] -
            angles[usable_indices[start]]))
        depth = float(np.percentile(segment, 70))
        continuity = 0.5 * (1.0 + math.cos(heading - previous_heading))
        forward = 0.5 * (1.0 + math.cos(heading))
        score = (0.40 * min(1.0, angular_width / 1.5) +
                 0.30 * min(1.0, depth / 2.5) +
                 0.20 * continuity + 0.10 * forward)
        if score > best_score:
            best_score = score
            best_heading = heading
    return float(np.clip(best_heading, -1.35, 1.35))


def _blend_direction_cues(corridor_heading, corridor_confidence,
                          gap_heading, minimum_corridor_weight=0.0,
                          support_threshold=0.12):
    """
    Fuse wall geometry and free-space cues without discarding a tangent.

    Corridor confidence measures how completely both walls define a centre,
    not whether a visible wall tangent has directional value.  Once there is
    material boundary support, retain a majority tangent vote while keeping
    low confidence available to the speed policy.
    """
    confidence = float(np.clip(corridor_confidence, 0.0, 1.0))
    minimum_weight = float(np.clip(
        minimum_corridor_weight, 0.0, 1.0))
    if confidence < float(support_threshold):
        weight = confidence
    else:
        weight = minimum_weight + (1.0 - minimum_weight) * confidence
    # Both component cues are already represented on the bounded local
    # forward interval, so a linear blend preserves the deployed baseline at
    # zero minimum weight and cannot cross the +/-pi discontinuity.
    return float(np.clip(
        weight * corridor_heading + (1.0 - weight) * gap_heading,
        -1.35, 1.35))


def _prefer_single_boundary_tangent(corridor_heading,
                                    corridor_confidence,
                                    gap_heading,
                                    single_boundary,
                                    confidence_threshold=0.25,
                                    conflict_threshold=0.25):
    """Resolve an ambiguous rear-reaching gap with a supported wall tangent."""
    return bool(
        single_boundary and
        corridor_confidence >= confidence_threshold and
        abs(corridor_heading) >= conflict_threshold and
        abs(gap_heading) >= conflict_threshold and
        corridor_heading * gap_heading < 0.0)


def slew_heading(target, previous, maximum_change):
    """Rate-limit a local heading cue across consecutive scan frames."""
    target = float(target)
    previous = float(previous)
    maximum_change = max(0.0, float(maximum_change))
    delta = math.atan2(
        math.sin(target - previous), math.cos(target - previous))
    return float(np.clip(
        previous + np.clip(delta, -maximum_change, maximum_change),
        -1.35, 1.35))


def direction_hint(points, hit_mask, angles, ranges,
                   previous_heading=0.0, fov_rad=2.0944,
                   maximum_change=math.inf, gap_fov_rad=None,
                   minimum_corridor_weight=0.0,
                   corridor_support_threshold=0.12,
                   single_boundary_confidence=0.25,
                   cue_conflict_threshold=0.25,
                   nominal_corridor_half_width=0.90,
                   single_boundary_corridor_weight=1.0):
    (corridor_heading, confidence, single_boundary,
     _offset_boundary_heading) = _corridor_cue(
        points, hit_mask, angles, fov_rad,
        nominal_half_width=nominal_corridor_half_width)
    if gap_fov_rad is None:
        gap_fov_rad = fov_rad
    gap_heading = _gap_heading(
        angles, ranges, previous_heading, gap_fov_rad)
    prefer_tangent = _prefer_single_boundary_tangent(
            corridor_heading, confidence, gap_heading, single_boundary,
            confidence_threshold=single_boundary_confidence,
            conflict_threshold=cue_conflict_threshold)
    if prefer_tangent:
        boundary_weight = float(np.clip(
            single_boundary_corridor_weight, 0.0, 1.0))
        raw_heading = (
            boundary_weight * corridor_heading +
            (1.0 - boundary_weight) * gap_heading)
    else:
        raw_heading = _blend_direction_cues(
            corridor_heading, confidence, gap_heading,
            minimum_corridor_weight=minimum_corridor_weight,
            support_threshold=corridor_support_threshold)
    heading = slew_heading(raw_heading, previous_heading, maximum_change)
    mode = 'corridor' if confidence >= 0.55 else 'reactive'
    return DirectionHint(
        heading=float(np.clip(heading, -1.35, 1.35)),
        corridor_confidence=confidence, mode=mode,
        corridor_heading=float(corridor_heading),
        gap_heading=float(gap_heading),
        single_boundary=bool(single_boundary),
        arbitration=('single_boundary_tangent' if prefer_tangent else
                     'blend'))
