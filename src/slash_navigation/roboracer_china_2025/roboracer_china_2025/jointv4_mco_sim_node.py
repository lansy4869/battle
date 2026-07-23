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

"""RViz bridge using the same vehicle contract as the formal MCO benchmark."""

import gym
import numpy as np
import rclpy

from f1tenth_gym_ros.gym_bridge import GymBridge


# Keep this explicit and identical to simulation/run_three_way_benchmark.py.
MCO_VEHICLE_PARAMETERS = {
    'mu': 1.0489,
    'C_Sf': 4.718,
    'C_Sr': 5.4562,
    'lf': 0.12,
    'lr': 0.13,
    'h': 0.074,
    'm': 3.74,
    'I': 0.04712,
    's_min': -0.35,
    's_max': 0.40,
    'sv_min': -3.2,
    'sv_max': 3.2,
    'v_switch': 7.319,
    'a_max': 2.5,
    'v_min': -1.0,
    'v_max': 3.0,
    'width': 0.36,
    'length': 0.56,
}

CONTROL_PUBLISH_PERIOD_S = 0.10
LIDAR_RANGE_MAX_M = 30.0


def ros_scan_contract(ranges):
    """Translate Gym's over-range sentinel to ROS no-return semantics."""
    scan = np.asarray(ranges, dtype=float).copy()
    scan[scan > LIDAR_RANGE_MAX_M] = np.inf
    return scan


class JointV4McoSimBridge(GymBridge):
    """Replace the stock 0.3302 m model with the 0.25 m MCO contract."""

    def __init__(self):
        super().__init__()
        map_path = str(self.get_parameter('map_path').value)
        map_ext = str(self.get_parameter('map_img_ext').value)
        agents = int(self.get_parameter('num_agent').value)
        lidar_x = float(
            self.get_parameter('scan_distance_to_base_link').value)
        self.env = gym.make(
            'f110_gym:f110-v0',
            map=map_path,
            map_ext=map_ext,
            num_agents=agents,
            timestep=0.01,
            lidar_dist=lidar_x,
            params=dict(MCO_VEHICLE_PARAMETERS))

        ego = [
            float(self.get_parameter('sx').value),
            float(self.get_parameter('sy').value),
            float(self.get_parameter('stheta').value),
        ]
        if agents == 2:
            opponent = [
                float(self.get_parameter('sx1').value),
                float(self.get_parameter('sy1').value),
                float(self.get_parameter('stheta1').value),
            ]
            poses = np.asarray([ego, opponent], dtype=float)
        else:
            poses = np.asarray([ego], dtype=float)
        self.obs, _, self.done, _ = self.env.reset(poses)
        self._update_sim_state()

        # The upstream visual bridge publishes scans every 4 ms.  Joint v4's
        # formal benchmark and deployment contract use a 10 Hz observation
        # cycle; feeding the Python planner at 250 Hz needlessly saturates a
        # CPU core and can trip the command safety deadlines.  Keep the Gym
        # physical integration timer at 100 Hz, but publish scan/odom/TF at
        # the controller rate.
        self.destroy_timer(self.timer)
        self.timer = self.create_timer(
            CONTROL_PUBLISH_PERIOD_S, self.timer_callback)
        self.get_logger().info(
            'MCO contract active: wheelbase=0.25 m, '
            'steering=[-0.35, 0.40] rad, speed<=3.0 m/s, '
            'control observations=10 Hz')

    def _update_sim_state(self):
        """Keep the visual bridge on the benchmark's LaserScan contract."""
        super()._update_sim_state()
        self.ego_scan = ros_scan_contract(self.ego_scan).tolist()
        if self.has_opp:
            self.opp_scan = ros_scan_contract(self.opp_scan).tolist()


def main(args=None):
    rclpy.init(args=args)
    node = JointV4McoSimBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
