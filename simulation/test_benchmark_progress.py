"""Unit tests for benchmark lap accounting and controller compatibility."""

import math
from types import SimpleNamespace

import numpy as np

from simulation.run_three_way_benchmark import (
    ProgressAccumulator,
    SlashController,
)


class _RingReference:
    def __init__(self):
        self.s = np.asarray([0.0, 1.0, 2.0, 3.0])
        self.length = 4.0

    def nearest(self, x, _y):
        index = int(round(x)) % len(self.s)
        return index, 0.0


def test_forward_wrap_after_full_progress_completes_lap():
    progress = ProgressAccumulator(_RingReference(), 0.0, 0.0)

    for index in (1.0, 2.0, 3.0, 0.0):
        progress.update(index, 0.0)

    assert progress.progress == 4.0
    assert progress.forward_wrap_count == 1
    assert progress.reverse_wrap_count == 0
    assert progress.full_lap_complete()


def test_reverse_crossing_does_not_complete_lap():
    progress = ProgressAccumulator(_RingReference(), 0.0, 0.0)

    progress.update(3.0, 0.0)

    assert progress.progress == -1.0
    assert progress.forward_wrap_count == 0
    assert progress.reverse_wrap_count == 1
    assert not progress.full_lap_complete()


def test_wrap_without_enough_net_progress_does_not_complete_lap():
    progress = ProgressAccumulator(_RingReference(), 3.0, 0.0)

    progress.update(0.0, 0.0)

    assert progress.forward_wrap_count == 1
    assert progress.progress == 1.0
    assert not progress.full_lap_complete()


def test_frozen_sequential_result_allows_missing_joint_diagnostics():
    result = SimpleNamespace(
        steering=0.1,
        speed=0.4,
        mode='corridor',
        reason='ok',
        free_distance=1.2,
        clearance=0.3,
        heading_hint=0.2,
        corridor_confidence=0.8,
    )
    planner = SimpleNamespace(plan=lambda *args, **kwargs: result)
    controller = SlashController.__new__(SlashController)
    controller.planner = planner

    command = controller.step(np.ones(8), 0.0, 0.0, 0.0)

    assert command['steering'] == 0.1
    assert command['speed'] == 0.4
    assert math.isnan(command['speed_limit'])
    assert math.isnan(command['joint_score'])
