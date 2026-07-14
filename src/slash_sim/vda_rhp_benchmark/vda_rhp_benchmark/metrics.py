"""Strict, time-base-aware offline benchmark metric computation."""

from collections.abc import Mapping
from dataclasses import asdict, dataclass, field
import math


_BOOLEAN_FIELDS = {
    "command_finite",
    "committed_valid",
    "fallback",
    "emergency_brake",
}
_CUMULATIVE_COUNT_FIELDS = {"collision_count", "reset_count", "lap_count"}
_INTEGER_FIELDS = _CUMULATIVE_COUNT_FIELDS | {
    "candidate_total",
    "candidate_feasible",
}
_OPTIONAL_FIELDS = (
    "collision_count",
    "reset_count",
    "command_finite",
    "command_speed_mps",
    "command_steering_rad",
    "candidate_total",
    "candidate_feasible",
    "committed_valid",
    "fallback",
    "emergency_brake",
    "independent_map_clearance_m",
    "independent_scan_clearance_m",
    "planner_reported_clearance_m",
    "curvature_1pm",
    "curvature_rate_1pm2",
    "lateral_error_m",
    "heading_error_rad",
    "planner_elapsed_s",
    "planner_deadline_s",
    "scan_stamp_s",
    "scan_observed_ros_s",
    "odom_stamp_s",
    "odom_observed_ros_s",
    "progress",
    "lap_count",
    "speed_mps",
)
_CLEARANCE_MEASUREMENT_FIELDS = {
    "independent_map_clearance_m",
    "independent_scan_clearance_m",
}
_SERIES_FIELDS = {"sim_time_s", "wall_elapsed_s", *_OPTIONAL_FIELDS}
_ALL_FIELDS = _SERIES_FIELDS


def _numeric_series(name, value):
    if isinstance(value, (str, bytes)) or not hasattr(value, "__iter__"):
        raise TypeError("{} must be a numeric series".format(name))
    normalized = []
    for item in value:
        if isinstance(item, bool) or not isinstance(item, (int, float)):
            raise TypeError("{} must contain numeric values".format(name))
        item = float(item)
        if not math.isfinite(item):
            raise ValueError("{} must contain only finite values".format(name))
        normalized.append(item)
    if not normalized:
        raise ValueError("{} must not be empty".format(name))
    return tuple(normalized)


def _boolean_series(name, value):
    if isinstance(value, (str, bytes)) or not hasattr(value, "__iter__"):
        raise TypeError("{} must be a boolean series".format(name))
    normalized = tuple(value)
    if not normalized:
        raise ValueError("{} must not be empty".format(name))
    if any(type(item) is not bool for item in normalized):
        raise TypeError("{} must contain boolean values".format(name))
    return normalized


def _count_series(name, value, cumulative=False):
    if isinstance(value, (str, bytes)) or not hasattr(value, "__iter__"):
        raise TypeError("{} must be an integer count series".format(name))
    normalized = tuple(value)
    if not normalized:
        raise ValueError("{} must not be empty".format(name))
    if any(
        isinstance(item, bool) or not isinstance(item, int) or item < 0
        for item in normalized
    ):
        raise ValueError("{} must contain non-negative integer counts".format(name))
    if cumulative and any(
        current < previous for previous, current in zip(normalized, normalized[1:])
    ):
        raise ValueError("{} must be monotonically non-decreasing".format(name))
    return normalized


def _geometry_number(name, value, positive=False):
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise TypeError("{} must be numeric".format(name))
    normalized = float(value)
    if not math.isfinite(normalized):
        raise ValueError("{} must be finite".format(name))
    if positive and normalized <= 0.0:
        raise ValueError("{} must be positive".format(name))
    return normalized


@dataclass(frozen=True)
class ClearanceGeometry:
    """Immutable physical geometry used by independent clearance evaluators."""

    vehicle_length_m: float
    vehicle_width_m: float
    laser_x_offset_m: float

    def __post_init__(self):
        object.__setattr__(
            self,
            "vehicle_length_m",
            _geometry_number(
                "vehicle_length_m", self.vehicle_length_m, positive=True
            ),
        )
        object.__setattr__(
            self,
            "vehicle_width_m",
            _geometry_number(
                "vehicle_width_m", self.vehicle_width_m, positive=True
            ),
        )
        object.__setattr__(
            self,
            "laser_x_offset_m",
            _geometry_number("laser_x_offset_m", self.laser_x_offset_m),
        )

    @classmethod
    def from_value(cls, value):
        if isinstance(value, cls):
            return cls(
                vehicle_length_m=value.vehicle_length_m,
                vehicle_width_m=value.vehicle_width_m,
                laser_x_offset_m=value.laser_x_offset_m,
            )
        if not isinstance(value, Mapping):
            raise TypeError(
                "clearance_geometry must be a mapping or ClearanceGeometry"
            )
        expected = {
            "vehicle_length_m",
            "vehicle_width_m",
            "laser_x_offset_m",
        }
        unknown = sorted(set(value) - expected)
        missing = sorted(expected - set(value))
        if unknown or missing:
            raise ValueError(
                "clearance_geometry fields mismatch "
                "(missing: {}, unknown: {})".format(missing, unknown)
            )
        return cls(**dict(value))


def _clearance_geometry_matches(first, second):
    if (
        type(first) is not ClearanceGeometry
        or type(second) is not ClearanceGeometry
    ):
        return False
    return all(
        math.isclose(observed, expected, rel_tol=0.0, abs_tol=1.0e-12)
        for observed, expected in (
            (first.vehicle_length_m, second.vehicle_length_m),
            (first.vehicle_width_m, second.vehicle_width_m),
            (first.laser_x_offset_m, second.laser_x_offset_m),
        )
    )


@dataclass(frozen=True)
class ClearanceMeasurement:
    """One clearance scalar inseparably bound to evaluated geometry."""

    clearance_m: float
    geometry: ClearanceGeometry

    def __post_init__(self):
        if isinstance(self.clearance_m, bool) or not isinstance(
            self.clearance_m, (int, float)
        ):
            raise TypeError("clearance_m must be numeric")
        clearance = float(self.clearance_m)
        if math.isnan(clearance) or clearance < 0.0:
            raise ValueError("clearance_m must be non-negative and not NaN")
        if type(self.geometry) is not ClearanceGeometry:
            raise TypeError("geometry must be a ClearanceGeometry")
        object.__setattr__(self, "clearance_m", clearance)


def _clearance_measurement_series(name, value):
    if isinstance(value, (str, bytes)) or not hasattr(value, "__iter__"):
        raise TypeError("{} must be a clearance measurement series".format(name))
    normalized = tuple(value)
    if not normalized:
        raise ValueError("{} must not be empty".format(name))
    if any(type(item) is not ClearanceMeasurement for item in normalized):
        raise TypeError(
            "{} must contain bound ClearanceMeasurement values".format(name)
        )
    if any(not math.isfinite(item.clearance_m) for item in normalized):
        raise ValueError("{} must contain finite measurements".format(name))
    reference = normalized[0].geometry
    if any(
        not _clearance_geometry_matches(item.geometry, reference)
        for item in normalized[1:]
    ):
        raise ValueError("{} measurements use inconsistent geometry".format(name))
    return normalized


@dataclass(frozen=True)
class MetricSamples:
    sim_time_s: tuple
    wall_elapsed_s: tuple
    collision_count: tuple = None
    reset_count: tuple = None
    command_finite: tuple = None
    command_speed_mps: tuple = None
    command_steering_rad: tuple = None
    candidate_total: tuple = None
    candidate_feasible: tuple = None
    committed_valid: tuple = None
    fallback: tuple = None
    emergency_brake: tuple = None
    independent_map_clearance_m: tuple = None
    independent_scan_clearance_m: tuple = None
    planner_reported_clearance_m: tuple = None
    curvature_1pm: tuple = None
    curvature_rate_1pm2: tuple = None
    lateral_error_m: tuple = None
    heading_error_rad: tuple = None
    planner_elapsed_s: tuple = None
    planner_deadline_s: tuple = None
    scan_stamp_s: tuple = None
    scan_observed_ros_s: tuple = None
    odom_stamp_s: tuple = None
    odom_observed_ros_s: tuple = None
    progress: tuple = None
    lap_count: tuple = None
    speed_mps: tuple = None
    clearance_geometry: ClearanceGeometry = field(init=False, default=None)

    def __post_init__(self):
        geometry = None
        for name in sorted(_CLEARANCE_MEASUREMENT_FIELDS):
            series = getattr(self, name)
            if (
                series
                and all(type(item) is ClearanceMeasurement for item in series)
            ):
                candidate = series[0].geometry
                if geometry is None:
                    geometry = candidate
                elif not _clearance_geometry_matches(candidate, geometry):
                    geometry = None
                    break
        object.__setattr__(self, "clearance_geometry", geometry)

    @classmethod
    def from_mapping(cls, samples):
        if not isinstance(samples, Mapping):
            raise TypeError("metric samples must be a mapping or MetricSamples")
        unknown = sorted(set(samples) - _ALL_FIELDS)
        if unknown:
            raise ValueError("unknown metric sample fields: {}".format(unknown))
        missing = [
            name for name in ("sim_time_s", "wall_elapsed_s") if name not in samples
        ]
        if missing:
            raise ValueError("missing required metric sample fields: {}".format(missing))

        normalized = {}
        for name in ("sim_time_s", "wall_elapsed_s") + _OPTIONAL_FIELDS:
            if name not in samples or samples[name] is None:
                normalized[name] = None
            elif name in _CLEARANCE_MEASUREMENT_FIELDS:
                normalized[name] = _clearance_measurement_series(
                    name, samples[name]
                )
            elif name in _BOOLEAN_FIELDS:
                normalized[name] = _boolean_series(name, samples[name])
            elif name in _INTEGER_FIELDS:
                normalized[name] = _count_series(
                    name,
                    samples[name],
                    cumulative=name in _CUMULATIVE_COUNT_FIELDS,
                )
            else:
                normalized[name] = _numeric_series(name, samples[name])

        sample_count = len(normalized["sim_time_s"])
        if sample_count < 2:
            raise ValueError("metric samples require at least two time samples")
        unequal = sorted(
            name
            for name, series in normalized.items()
            if series is not None and len(series) != sample_count
        )
        if unequal:
            raise ValueError(
                "all metric series must have equal length; mismatched: {}".format(
                    unequal
                )
            )

        sim_time = normalized["sim_time_s"]
        wall_time = normalized["wall_elapsed_s"]
        if any(current < previous for previous, current in zip(sim_time, sim_time[1:])):
            raise ValueError("sim_time_s must be monotonically non-decreasing")
        if any(current <= previous for previous, current in zip(wall_time, wall_time[1:])):
            raise ValueError("wall_elapsed_s must be strictly monotonically increasing")

        for first, second, label in (
            ("candidate_total", "candidate_feasible", "candidate count pair"),
            ("planner_elapsed_s", "planner_deadline_s", "planner deadline"),
            ("scan_stamp_s", "scan_observed_ros_s", "scan age"),
            ("odom_stamp_s", "odom_observed_ros_s", "odom age"),
        ):
            if (normalized[first] is None) != (normalized[second] is None):
                raise ValueError("{} series must be supplied as a pair".format(label))

        if normalized["candidate_total"] is not None and any(
            feasible > total
            for total, feasible in zip(
                normalized["candidate_total"], normalized["candidate_feasible"]
            )
        ):
            raise ValueError("candidate_feasible cannot exceed candidate_total")

        for name in (
            "planner_reported_clearance_m",
            "planner_elapsed_s",
            "planner_deadline_s",
            "speed_mps",
        ):
            series = normalized[name]
            if series is not None and any(value < 0.0 for value in series):
                raise ValueError("{} must contain non-negative values".format(name))
        deadline = normalized["planner_deadline_s"]
        if deadline is not None and any(value <= 0.0 for value in deadline):
            raise ValueError("planner_deadline_s must contain positive values")

        clearance_series = tuple(
            normalized[name]
            for name in sorted(_CLEARANCE_MEASUREMENT_FIELDS)
            if normalized[name] is not None
        )
        geometry = clearance_series[0][0].geometry if clearance_series else None
        if any(
            not _clearance_geometry_matches(series[0].geometry, geometry)
            for series in clearance_series[1:]
        ):
            raise ValueError(
                "independent clearance sources use inconsistent geometry"
            )
        normalized.pop("clearance_geometry", None)
        result = cls(**normalized)
        object.__setattr__(result, "clearance_geometry", geometry)
        return result


@dataclass(frozen=True)
class CaseMetrics:
    sample_count: int
    collision_count: int = None
    reset_count: int = None
    command_finite_violations: int = None
    maximum_command_speed_mps: float = None
    maximum_absolute_steering_rad: float = None
    candidate_feasible_rate: float = None
    committed_coverage: float = None
    fallback_rate: float = None
    emergency_brake_rate: float = None
    minimum_clearance_measurement: ClearanceMeasurement = None
    minimum_clearance_m: float = field(init=False, default=None)
    clearance_geometry: ClearanceGeometry = field(init=False, default=None)
    planner_clearance_discrepancy_max_m: float = None
    maximum_absolute_curvature_1pm: float = None
    maximum_absolute_curvature_rate_1pm2: float = None
    lateral_error_rms_m: float = None
    heading_error_rms_rad: float = None
    planner_latency_p50_s: float = None
    planner_latency_p95_s: float = None
    planner_latency_p99_s: float = None
    deadline_miss_rate: float = None
    scan_age_p95_s: float = None
    scan_age_slope_s_per_s: float = None
    odom_age_p95_s: float = None
    odom_age_slope_s_per_s: float = None
    progress_delta: float = None
    progress_final: float = None
    lap_count: int = None
    speed_p50_mps: float = None
    speed_p90_mps: float = None
    speed_p99_mps: float = None
    real_time_factor: float = None

    def __post_init__(self):
        measurement = self.minimum_clearance_measurement
        if measurement is None:
            return
        if type(measurement) is not ClearanceMeasurement:
            raise TypeError(
                "minimum_clearance_measurement must be a ClearanceMeasurement"
            )
        object.__setattr__(
            self, "minimum_clearance_m", measurement.clearance_m
        )
        object.__setattr__(self, "clearance_geometry", measurement.geometry)

    def to_dict(self):
        return asdict(self)


def _rate(values):
    if values is None:
        return None
    return sum(1 for value in values if value) / float(len(values))


def _maximum_absolute(values):
    if values is None:
        return None
    return max(abs(value) for value in values)


def _rms(values):
    if values is None:
        return None
    return math.sqrt(sum(value * value for value in values) / float(len(values)))


def _percentile(values, percentile):
    if values is None:
        return None
    ordered = sorted(values)
    if len(ordered) == 1:
        return ordered[0]
    position = (len(ordered) - 1) * percentile
    lower = int(math.floor(position))
    upper = int(math.ceil(position))
    if lower == upper:
        return ordered[lower]
    fraction = position - lower
    return ordered[lower] + fraction * (ordered[upper] - ordered[lower])


def _least_squares_slope(x_values, y_values):
    x_mean = sum(x_values) / float(len(x_values))
    y_mean = sum(y_values) / float(len(y_values))
    numerator = sum(
        (x_value - x_mean) * (y_value - y_mean)
        for x_value, y_value in zip(x_values, y_values)
    )
    denominator = sum((x_value - x_mean) ** 2 for x_value in x_values)
    if denominator <= 0.0:
        raise ValueError("wall_elapsed_s cannot support an age slope")
    return numerator / denominator


def _transport_age(stamps, observed, wall_elapsed, label):
    if stamps is None:
        return None, None
    ages = tuple(
        observed_time - stamp
        for stamp, observed_time in zip(stamps, observed)
    )
    if any(age < 0.0 for age in ages):
        raise ValueError("negative {} transport age is invalid".format(label))
    return _percentile(ages, 0.95), _least_squares_slope(wall_elapsed, ages)


def compute_case_metrics(samples):
    """Compute deterministic case metrics from synchronized evidence series."""

    if isinstance(samples, MetricSamples):
        normalized = MetricSamples.from_mapping(
            {
                name: getattr(samples, name)
                for name in _ALL_FIELDS
                if getattr(samples, name) is not None
            }
        )
    else:
        normalized = MetricSamples.from_mapping(samples)

    independent_clearance = None
    minimum_clearance_measurement = None
    if (
        normalized.independent_map_clearance_m is not None
        and normalized.independent_scan_clearance_m is not None
    ):
        independent_measurements = tuple(
            (
                map_clearance
                if map_clearance.clearance_m <= scan_clearance.clearance_m
                else scan_clearance
            )
            for map_clearance, scan_clearance in zip(
                normalized.independent_map_clearance_m,
                normalized.independent_scan_clearance_m,
            )
        )
        independent_clearance = tuple(
            measurement.clearance_m
            for measurement in independent_measurements
        )
        minimum_clearance_measurement = min(
            independent_measurements,
            key=lambda measurement: measurement.clearance_m,
        )

    planner_discrepancy = None
    if (
        independent_clearance is not None
        and normalized.planner_reported_clearance_m is not None
    ):
        planner_discrepancy = max(
            abs(reported - independent)
            for reported, independent in zip(
                normalized.planner_reported_clearance_m,
                independent_clearance,
            )
        )

    planner_p50 = planner_p95 = planner_p99 = deadline_miss_rate = None
    if normalized.planner_elapsed_s is not None:
        planner_p50 = _percentile(normalized.planner_elapsed_s, 0.50)
        planner_p95 = _percentile(normalized.planner_elapsed_s, 0.95)
        planner_p99 = _percentile(normalized.planner_elapsed_s, 0.99)
        deadline_miss_rate = sum(
            elapsed >= deadline
            for elapsed, deadline in zip(
                normalized.planner_elapsed_s, normalized.planner_deadline_s
            )
        ) / float(len(normalized.planner_elapsed_s))

    scan_age_p95, scan_age_slope = _transport_age(
        normalized.scan_stamp_s,
        normalized.scan_observed_ros_s,
        normalized.wall_elapsed_s,
        "scan",
    )
    odom_age_p95, odom_age_slope = _transport_age(
        normalized.odom_stamp_s,
        normalized.odom_observed_ros_s,
        normalized.wall_elapsed_s,
        "odom",
    )

    sim_delta = normalized.sim_time_s[-1] - normalized.sim_time_s[0]
    wall_delta = normalized.wall_elapsed_s[-1] - normalized.wall_elapsed_s[0]
    real_time_factor = sim_delta / wall_delta

    return CaseMetrics(
        sample_count=len(normalized.sim_time_s),
        collision_count=(
            max(normalized.collision_count)
            if normalized.collision_count is not None
            else None
        ),
        reset_count=(
            max(normalized.reset_count) if normalized.reset_count is not None else None
        ),
        command_finite_violations=(
            sum(not value for value in normalized.command_finite)
            if normalized.command_finite is not None
            else None
        ),
        maximum_command_speed_mps=_maximum_absolute(
            normalized.command_speed_mps
        ),
        maximum_absolute_steering_rad=_maximum_absolute(
            normalized.command_steering_rad
        ),
        candidate_feasible_rate=(
            sum(normalized.candidate_feasible)
            / float(sum(normalized.candidate_total))
            if normalized.candidate_total is not None
            and sum(normalized.candidate_total) > 0
            else None
        ),
        committed_coverage=_rate(normalized.committed_valid),
        fallback_rate=_rate(normalized.fallback),
        emergency_brake_rate=_rate(normalized.emergency_brake),
        minimum_clearance_measurement=minimum_clearance_measurement,
        planner_clearance_discrepancy_max_m=planner_discrepancy,
        maximum_absolute_curvature_1pm=_maximum_absolute(
            normalized.curvature_1pm
        ),
        maximum_absolute_curvature_rate_1pm2=_maximum_absolute(
            normalized.curvature_rate_1pm2
        ),
        lateral_error_rms_m=_rms(normalized.lateral_error_m),
        heading_error_rms_rad=_rms(normalized.heading_error_rad),
        planner_latency_p50_s=planner_p50,
        planner_latency_p95_s=planner_p95,
        planner_latency_p99_s=planner_p99,
        deadline_miss_rate=deadline_miss_rate,
        scan_age_p95_s=scan_age_p95,
        scan_age_slope_s_per_s=scan_age_slope,
        odom_age_p95_s=odom_age_p95,
        odom_age_slope_s_per_s=odom_age_slope,
        progress_delta=(
            normalized.progress[-1] - normalized.progress[0]
            if normalized.progress is not None
            else None
        ),
        progress_final=(
            normalized.progress[-1] if normalized.progress is not None else None
        ),
        lap_count=(max(normalized.lap_count) if normalized.lap_count else None),
        speed_p50_mps=_percentile(normalized.speed_mps, 0.50),
        speed_p90_mps=_percentile(normalized.speed_mps, 0.90),
        speed_p99_mps=_percentile(normalized.speed_mps, 0.99),
        real_time_factor=real_time_factor,
    )


__all__ = (
    "CaseMetrics",
    "ClearanceGeometry",
    "ClearanceMeasurement",
    "MetricSamples",
    "compute_case_metrics",
)
