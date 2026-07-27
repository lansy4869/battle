import math

from v5_scan_self_filter_core import (
    mask_self_occlusion,
    mask_self_occlusion_sectors,
)


def test_masks_only_near_returns_inside_measured_self_sector():
    ranges = [0.1, 0.2, 0.4, 0.1, math.inf]
    filtered, count = mask_self_occlusion(
        ranges,
        angle_min=0.0,
        angle_increment=0.5,
        sector_min_angle=0.75,
        sector_max_angle=2.25,
        self_range_max=0.3,
    )
    assert filtered[:3] == ranges[:3]
    assert math.isinf(filtered[3])
    assert math.isinf(filtered[4])
    assert count == 1


def test_does_not_mask_real_obstacle_beyond_self_range():
    filtered, count = mask_self_occlusion(
        [0.31],
        angle_min=1.0,
        angle_increment=0.1,
        sector_min_angle=0.75,
        sector_max_angle=2.25,
        self_range_max=0.3,
    )
    assert filtered == [0.31]
    assert count == 0


def test_measured_sector_boundaries_are_inclusive():
    filtered, count = mask_self_occlusion(
        [0.35, 0.35, 0.35],
        angle_min=0.65,
        angle_increment=1.025,
        sector_min_angle=0.65,
        sector_max_angle=2.70,
        self_range_max=0.35,
    )
    assert all(math.isinf(value) for value in filtered)
    assert count == 3


def test_masks_two_disjoint_measured_self_sectors_only():
    filtered, count = mask_self_occlusion_sectors(
        [0.2, 0.2, 0.2, 0.2, 0.2],
        angle_min=-2.2,
        angle_increment=0.8,
        sectors=[
            (-2.25, -2.05, 0.30),
            (0.65, 2.70, 0.35),
        ],
    )
    assert math.isinf(filtered[0])
    assert filtered[1:4] == [0.2, 0.2, 0.2]
    assert math.isinf(filtered[4])
    assert count == 2


def test_raised_wheel_radial_filter_masks_full_near_ring_only():
    filtered, count = mask_self_occlusion(
        [0.35, 0.20, 0.36],
        angle_min=-math.pi,
        angle_increment=math.pi,
        sector_min_angle=-math.pi,
        sector_max_angle=math.pi,
        self_range_max=0.35,
    )
    assert math.isinf(filtered[0])
    assert math.isinf(filtered[1])
    assert filtered[2] == 0.36
    assert count == 2
