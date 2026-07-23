# Copyright 2026 jetson
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
# http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

import math

import numpy as np

from roboracer_china_2025.jointv4_mco_sim_node import ros_scan_contract


def test_gym_over_range_is_published_as_ros_no_return():
    converted = ros_scan_contract([0.42, 30.0, 30.0001, 52.0])

    assert np.array_equal(converted[:2], [0.42, 30.0])
    assert math.isinf(converted[2])
    assert math.isinf(converted[3])


def test_scan_contract_does_not_hide_non_over_range_faults():
    converted = ros_scan_contract([math.nan, -1.0, 0.0, math.inf])

    assert math.isnan(converted[0])
    assert np.array_equal(converted[1:3], [-1.0, 0.0])
    assert math.isinf(converted[3])
