"""Closed-loop regressions for the two observed joint-score orbit failures.

These tests deliberately exercise only the planner core in F1TENTH Gym.  The
ROS arm/mux/watchdog/applied-feedback chain is outside this regression scope.
"""

import math

import numpy as np
import pytest

from simulation.run_three_way_benchmark import (
    EXAMPLE_MAP_STEM,
    EXAMPLE_WAYPOINT_PATH,
    SlashController,
    TrackReference,
    deployed_parameters,
    load_current_planner_module,
    run_episode,
    sha256_path,
)


MAP_SHA256 = "7b77de5e7aff40c35172db9b57a78ece8e468b167b8edd2082e7b13ba4c980e4"
REFERENCE_SHA256 = (
    "ff8b4cf0317009661b2a09046823b199fc85deae4a47b5b1da8ac620d994de0d"
)
TAIL_START_S = 9.0


@pytest.fixture(scope="module")
def closed_loop_context():
    assert sha256_path(str(EXAMPLE_MAP_STEM) + ".png") == MAP_SHA256
    assert sha256_path(EXAMPLE_WAYPOINT_PATH) == REFERENCE_SHA256
    module = load_current_planner_module()
    controller = SlashController(
        "slash_marc_joint", module, deployed_parameters()
    )
    reference = TrackReference(EXAMPLE_WAYPOINT_PATH, "example_waypoints")
    return controller, reference


def _tail_metrics(traces):
    tail = [item for item in traces if item["time_s"] >= TAIL_START_S]
    assert len(tail) >= 2
    xy = np.asarray([[item["x_m"], item["y_m"]] for item in tail])
    yaw = np.asarray([item["yaw_rad"] for item in tail])
    delta_xy = np.diff(xy, axis=0)
    travel = float(np.sum(np.linalg.norm(delta_xy, axis=1)))
    chord = float(np.linalg.norm(xy[-1] - xy[0]))
    delta_yaw = np.arctan2(
        np.sin(np.diff(yaw)), np.cos(np.diff(yaw))
    )
    signed_yaw = float(np.sum(delta_yaw))
    progress = float(tail[-1]["progress_m"] - tail[0]["progress_m"])
    return {
        "travel_m": travel,
        "progress_m": progress,
        "chord_ratio": chord / max(travel, 1.0e-9),
        "progress_ratio": progress / max(travel, 1.0e-9),
        "signed_yaw_rad": signed_yaw,
    }


def _is_stable_orbit(metrics):
    return (
        metrics["travel_m"] >= 3.0
        and abs(metrics["signed_yaw_rad"]) >= 1.5 * math.pi
        and metrics["chord_ratio"] <= 0.30
        and metrics["progress_ratio"] <= 0.25
    )


@pytest.mark.parametrize(
    "scenario_name,start_pose,seed",
    [
        (
            "segment_0_seed_11_weight_regression",
            np.asarray(
                [1.0748956, -0.1528569, 1.6057471285687428],
                dtype=np.float64,
            ),
            11,
        ),
        (
            "segment_0_orbit_regression",
            np.asarray(
                [1.0748956, -0.1528569, 1.6057471285687428],
                dtype=np.float64,
            ),
            29,
        ),
        (
            "segment_1_orbit_regression",
            np.asarray(
                [-41.0510561, 25.2780647, -2.9963552113491763],
                dtype=np.float64,
            ),
            29,
        ),
    ],
)
def test_joint_score_does_not_settle_into_observed_orbit(
    closed_loop_context, scenario_name, start_pose, seed
):
    controller, reference = closed_loop_context
    episode, traces = run_episode(
        controller=controller,
        reference=reference,
        scenario_name=scenario_name,
        start_pose=start_pose,
        seed=seed,
        duration=14.0,
        battle_speed_cap=1.2,
        map_stem=EXAMPLE_MAP_STEM,
    )
    metrics = _tail_metrics(traces)
    diagnostic = "episode=%r tail=%r" % (episode, metrics)

    assert episode["horizon_complete"], diagnostic
    assert not episode["collision"], diagnostic
    assert not episode["error"], diagnostic
    assert metrics["travel_m"] >= 2.5, diagnostic
    assert metrics["progress_m"] >= 1.0, diagnostic
    assert not _is_stable_orbit(metrics), diagnostic
