import numpy as np

from f1tenth_gym_ros_bridge.simulation_state import (
    CommandWatchdog,
    ExperimentAccumulator,
    RelativeOdomOrigin,
)


def test_collision_is_latched_and_reset_count_stays_zero_without_auto_reset():
    acc = ExperimentAccumulator(np.array([[0.0, 0.0], [1.0, 0.0], [1.0, 1.0]]))
    acc.update(0.5, 0.0, collision=True, reset_happened=False, now_s=2.0)
    acc.update(0.6, 0.0, collision=False, reset_happened=False, now_s=2.1)
    assert acc.collision_count == 1
    assert acc.collision
    assert acc.reset_count == 0


def test_crossing_start_after_forward_progress_increments_lap_once():
    centerline = np.array([[0.0, 0.0], [1.0, 0.0], [1.0, 1.0], [0.0, 1.0]])
    acc = ExperimentAccumulator(centerline)
    for index, point in enumerate((centerline[1], centerline[2], centerline[3], centerline[0])):
        acc.update(float(point[0]), float(point[1]), False, False, float(index + 1))
    assert acc.lap_count == 1
    assert acc.last_lap_time_s > 0.0


def test_start_line_jitter_and_teleport_do_not_increment_lap():
    centerline = np.array([[0.0, 0.0], [1.0, 0.0], [1.0, 1.0], [0.0, 1.0]])
    acc = ExperimentAccumulator(
        centerline,
        minimum_lap_fraction=0.90,
        maximum_step_fraction=0.30,
    )
    for point in (centerline[0], centerline[3], centerline[0], centerline[2]):
        acc.update(float(point[0]), float(point[1]), False, False, 1.0)
    assert acc.lap_count == 0
    assert acc.rejected_progress_jump_count >= 1


def test_relative_odom_starts_at_zero_and_never_uses_map_frame():
    origin = RelativeOdomOrigin(x_m=10.0, y_m=-3.0, yaw_rad=0.5)
    relative = origin.to_relative(x_m=10.0, y_m=-3.0, yaw_rad=0.5)
    assert np.allclose((relative.x_m, relative.y_m, relative.yaw_rad), (0.0, 0.0, 0.0))


def test_relative_odom_rotates_translation_into_zero_origin_frame():
    origin = RelativeOdomOrigin(x_m=10.0, y_m=-3.0, yaw_rad=np.pi / 2.0)
    relative = origin.to_relative(x_m=10.0, y_m=-2.0, yaw_rad=np.pi / 2.0)
    assert np.allclose((relative.x_m, relative.y_m, relative.yaw_rad), (1.0, 0.0, 0.0))


def test_command_watchdog_returns_zero_after_timeout():
    watchdog = CommandWatchdog(timeout_s=0.20)
    watchdog.update(steering_rad=0.1, speed_mps=2.0, stamp_s=1.0)
    assert watchdog.command_at(1.19).speed_mps == 2.0
    assert watchdog.command_at(1.21).speed_mps == 0.0


def test_initial_reset_pose_sets_progress_baseline_without_counting_a_reset():
    centerline = np.array([[0.0, 0.0], [1.0, 0.0], [1.0, 1.0], [0.0, 1.0]])
    acc = ExperimentAccumulator(centerline)
    acc.initialize(x_m=1.0, y_m=1.0, now_s=0.0)

    acc.update(0.0, 1.0, collision=False, reset_happened=False, now_s=1.0)

    assert acc.progress_m == 1.0
    assert acc.lap_count == 0
    assert acc.rejected_progress_jump_count == 0
    assert acc.reset_count == 0
