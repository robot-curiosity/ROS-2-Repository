"""Standalone arm and camera rig: detector (with ground projection) and arm.

No drive, sonar, behavior or GPS. The camera pose is the rig: group in
config/robot.yaml, measured from the ARM BASE; it overrides the detector's
camera pose so /vision/target base_x/base_y are arm-base metres, and the
arm's IK mount is put at that origin (rig_logic.detector_overrides and
arm_overrides). Then run `ros2 run trash_vision rig_pick`.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
import yaml

from trash_vision import rig_logic as rl


def generate_launch_description():
    params = os.path.join(
        get_package_share_directory('trash_vision'), 'config', 'robot.yaml')
    with open(params) as f:
        rig = rl.rig_params(yaml.safe_load(f))
    return LaunchDescription([
        Node(package='trash_vision', executable='detector', name='detector',
             output='screen',
             parameters=[params, rl.detector_overrides(rig)]),
        Node(package='trash_vision', executable='arm', name='arm',
             output='screen', parameters=[params, rl.arm_overrides(rig)]),
    ])
