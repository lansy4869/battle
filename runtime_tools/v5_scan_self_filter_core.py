"""Pure LaserScan self-occlusion filtering for the raised-wheel rig."""

import math


def mask_self_occlusion(
    ranges,
    angle_min,
    angle_increment,
    sector_min_angle,
    sector_max_angle,
    self_range_max,
):
    filtered = list(ranges)
    masked_count = 0
    for index, value in enumerate(filtered):
        numeric = float(value)
        angle = float(angle_min) + index * float(angle_increment)
        if (
            float(sector_min_angle) <= angle <= float(sector_max_angle)
            and math.isfinite(numeric)
            and 0.0 < numeric <= float(self_range_max)
        ):
            filtered[index] = math.inf
            masked_count += 1
    return filtered, masked_count


def mask_self_occlusion_sectors(
    ranges,
    angle_min,
    angle_increment,
    sectors,
):
    filtered = list(ranges)
    masked_count = 0
    for sector_min, sector_max, range_max in sectors:
        filtered, sector_count = mask_self_occlusion(
            filtered,
            angle_min,
            angle_increment,
            sector_min,
            sector_max,
            range_max,
        )
        masked_count += sector_count
    return filtered, masked_count
