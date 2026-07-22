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

"""Vehicle-width-aware disparity extension."""

import math

import numpy as np


def extend_disparities(ranges, angle_increment, inflation_radius=0.24,
                       jump_threshold=0.25):
    """Extend the near side of range discontinuities over vehicle width."""
    source = np.asarray(ranges, dtype=np.float64)
    output = source.copy()
    if source.size < 2:
        return output
    step = abs(float(angle_increment))
    if not math.isfinite(step) or step <= 1.0e-9:
        raise ValueError('angle_increment must be non-zero')

    jumps = np.flatnonzero(np.abs(np.diff(source)) >= float(jump_threshold))
    for index in jumps:
        left = float(source[index])
        right = float(source[index + 1])
        near = min(left, right)
        if not math.isfinite(near) or near <= 0.0:
            continue
        ratio = min(float(inflation_radius) / max(near, inflation_radius), 1.0)
        count = max(1, int(math.ceil(math.asin(ratio) / step)))
        if left <= right:
            stop = min(source.size, index + 1 + count)
            output[index + 1:stop] = np.minimum(
                output[index + 1:stop], near)
        else:
            start = max(0, index + 1 - count)
            output[start:index + 1] = np.minimum(
                output[start:index + 1], near)
    return output
