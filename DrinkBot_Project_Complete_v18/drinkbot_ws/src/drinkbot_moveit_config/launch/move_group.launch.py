#!/usr/bin/env python3
"""Start move_group for the DrinkBot arm.

Uses MoveItConfigsBuilder, which auto-discovers the conventionally named
files in config/: drinkbot.urdf.xacro, drinkbot.srdf, kinematics.yaml,
joint_limits.yaml, ompl_planning.yaml, moveit_controllers.yaml.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description():
    pkg = get_package_share_directory("drinkbot_moveit_config")
    use_sim_time = LaunchConfiguration("use_sim_time")

    moveit_config = (
        MoveItConfigsBuilder("drinkbot", package_name="drinkbot_moveit_config")
        .robot_description_semantic(os.path.join(pkg, "config", "drinkbot.srdf"))
        # Load ONLY the OMPL pipeline. With load_all (the default when no
        # pipelines are given) Humble's builder also loads chomp and pilz,
        # and pilz raises FileNotFoundError unless a
        # config/pilz_cartesian_limits.yaml exists.
        .planning_pipelines(default_planning_pipeline="ompl", pipelines=["ompl"])
        .to_dict()
    )

    move_group_node = Node(
        package="moveit_ros_move_group",
        executable="move_group",
        name="move_group",
        output="screen",
        parameters=[
            moveit_config,
            {
                "use_sim_time": use_sim_time,
                # Let RViz pick up the SRDF straight from move_group.
                "publish_robot_description_semantic": True,
            },
        ],
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "use_sim_time",
                default_value="true",
                description="Use the /clock topic published by Gazebo.",
            ),
            move_group_node,
        ]
    )
