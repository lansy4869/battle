"""Canonical vehicle geometry and F110 dynamics for VDA-RHP experiments."""

from dataclasses import dataclass
import math
from types import MappingProxyType


RESOLVED_VEHICLE_PARAMETERS = MappingProxyType(
    {
        "vehicle_length": 0.50,
        "vehicle_width": 0.29,
        "vehicle_wheelbase": 0.25,
        "vehicle_lf": 0.125,
        "vehicle_lr": 0.125,
        "laser_x_offset": 0.12,
    }
)

F110_DEFAULT_DYNAMICS = MappingProxyType(
    {
        "mu": 1.0489,
        "C_Sf": 4.718,
        "C_Sr": 5.4562,
        "h": 0.074,
        "m": 3.74,
        "I": 0.04712,
        "s_min": -0.4189,
        "s_max": 0.4189,
        "sv_min": -3.2,
        "sv_max": 3.2,
        "v_switch": 7.319,
        "a_max": 9.51,
        "v_min": -5.0,
        "v_max": 20.0,
    }
)

_REQUIRED_GEOMETRY = MappingProxyType(
    {
        "length_m": RESOLVED_VEHICLE_PARAMETERS["vehicle_length"],
        "width_m": RESOLVED_VEHICLE_PARAMETERS["vehicle_width"],
        "wheelbase_m": RESOLVED_VEHICLE_PARAMETERS["vehicle_wheelbase"],
        "lf_m": RESOLVED_VEHICLE_PARAMETERS["vehicle_lf"],
        "lr_m": RESOLVED_VEHICLE_PARAMETERS["vehicle_lr"],
        "lidar_dist_m": RESOLVED_VEHICLE_PARAMETERS["laser_x_offset"],
    }
)


@dataclass(frozen=True)
class VehicleContract:
    """Fail-closed vehicle definition shared by all experiment components."""

    length_m: float
    width_m: float
    wheelbase_m: float
    lf_m: float
    lr_m: float
    lidar_dist_m: float

    def __post_init__(self) -> None:
        for name, expected in _REQUIRED_GEOMETRY.items():
            value = getattr(self, name)
            is_number = (
                not isinstance(value, bool)
                and isinstance(value, (int, float))
            )
            is_required_value = is_number and math.isfinite(float(value))
            is_required_value = is_required_value and math.isclose(
                float(value), expected, rel_tol=0.0, abs_tol=1.0e-12
            )
            if not is_required_value:
                raise ValueError(
                    "{} must equal resolved vehicle contract value {}".format(
                        name, expected
                    )
                )
        if not math.isclose(
            float(self.lf_m) + float(self.lr_m),
            float(self.wheelbase_m),
            rel_tol=0.0,
            abs_tol=1.0e-12,
        ):
            raise ValueError("lf_m + lr_m must equal wheelbase_m")

    def gym_params(self):
        """Return a fresh complete parameter dictionary for ``f110-v0``."""

        parameters = dict(F110_DEFAULT_DYNAMICS)
        parameters.update(
            {
                "lf": float(self.lf_m),
                "lr": float(self.lr_m),
                "length": float(self.length_m),
                "width": float(self.width_m),
            }
        )
        return parameters


def make_vehicle_contract(
    *, length_m, width_m, wheelbase_m, lf_m, lr_m, lidar_dist_m
):
    """Parse configured values into the one supported experiment contract."""

    return VehicleContract(
        length_m=length_m,
        width_m=width_m,
        wheelbase_m=wheelbase_m,
        lf_m=lf_m,
        lr_m=lr_m,
        lidar_dist_m=lidar_dist_m,
    )


__all__ = (
    "F110_DEFAULT_DYNAMICS",
    "RESOLVED_VEHICLE_PARAMETERS",
    "VehicleContract",
    "make_vehicle_contract",
)
