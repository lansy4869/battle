"""Pure decision logic for the raised-wheel v5 hardware guard."""

from dataclasses import dataclass
import math
from typing import Optional


@dataclass(frozen=True)
class GuardConfig:
    candidate_timeout_s: float = 0.20
    scan_timeout_s: float = 0.20
    odom_timeout_s: float = 0.20
    joy_timeout_s: float = 0.20
    max_speed_mps: float = 0.30
    max_steering_rad: float = 0.22


@dataclass(frozen=True)
class Candidate:
    speed_mps: float
    steering_rad: float


@dataclass(frozen=True)
class GuardInputs:
    now_s: float
    candidate: Optional[Candidate]
    candidate_received_s: Optional[float]
    scan_received_s: Optional[float]
    odom_received_s: Optional[float]
    joy_received_s: Optional[float]
    deadman_pressed: bool


@dataclass(frozen=True)
class GuardDecision:
    allow: bool
    speed_mps: float
    steering_rad: float
    reason: str


def _stop(reason):
    return GuardDecision(False, 0.0, 0.0, reason)


def _fresh(now_s, received_s, timeout_s):
    if received_s is None:
        return False
    age_s = now_s - received_s
    return -0.01 <= age_s <= timeout_s


def evaluate_guard(armed, inputs, config):
    """Return a fail-closed, hard-limited decision for one guard tick."""
    if not armed:
        return _stop("disarmed")
    if not _fresh(inputs.now_s, inputs.joy_received_s, config.joy_timeout_s):
        return _stop("joy_stale")
    if not inputs.deadman_pressed:
        return _stop("deadman_released")
    if not _fresh(
        inputs.now_s,
        inputs.candidate_received_s,
        config.candidate_timeout_s,
    ):
        return _stop("candidate_stale")
    if not _fresh(inputs.now_s, inputs.scan_received_s, config.scan_timeout_s):
        return _stop("scan_stale")
    if not _fresh(inputs.now_s, inputs.odom_received_s, config.odom_timeout_s):
        return _stop("odom_stale")
    if inputs.candidate is None:
        return _stop("candidate_missing")

    speed = float(inputs.candidate.speed_mps)
    steering = float(inputs.candidate.steering_rad)
    if not math.isfinite(speed) or not math.isfinite(steering):
        return _stop("candidate_non_finite")
    if speed < 0.0:
        return _stop("reverse_rejected")

    max_speed = max(0.0, float(config.max_speed_mps))
    max_steering = max(0.0, abs(float(config.max_steering_rad)))
    return GuardDecision(
        True,
        min(speed, max_speed),
        min(max(steering, -max_steering), max_steering),
        "authorized",
    )
