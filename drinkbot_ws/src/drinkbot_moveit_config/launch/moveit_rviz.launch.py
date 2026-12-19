#!/usr/bin/env python3
"""Start RViz with the DrinkBot MoveIt configuration.

The RViz MoveIt panel needs robot_description_kinematics (kinematics.yaml)
and the planning-pipeline parameters in its own namespace, otherwise it
logs "No kinematics plugins defined" and the interactive markers stay
inert. robot_description / robot_description_semantic are received over
topics (robot_state_publisher + move_group).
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
    rviz_config = os.path.join(pkg, "config", "drinkbot.rviz")

    moveit_config = (
        MoveItConfigsBuilder("drinkbot", package_name="drinkbot_moveit_config")
        .robot_description_semantic(os.path.join(pkg, "config", "drinkbot.srdf"))
        # OMPL only -- see move_group.launch.py for the reason.
        .planning_pipelines(default_planning_pipeline="ompl", pipelines=["ompl"])
        .to_dict()
    )

    # to_dict() flattens MoveItConfigs: "robot_description" and
    # "robot_description_semantic" are plain STRINGS (the URDF/SRDF XML) and
    # "robot_description_kinematics" is the inner {group: solver} dict.
    # A bare string appended to Node(parameters=...) is interpreted by
    # launch_ros as a YAML parameter-file path -- that is exactly what the
    # "Parameter file path is not a file: <?xml ..." warnings were -- so
    # every entry must be wrapped in a dict keyed by the real parameter name.
    rviz_params = [
        {"robot_description": moveit_config["robot_description"]},
        {"robot_description_semantic": moveit_config["robot_description_semantic"]},
        {
            "robot_description_kinematics":
                moveit_config["robot_description_kinematics"],
        },
        {
            "planning_pipelines": moveit_config["planning_pipelines"],
            "default_planning_pipeline": moveit_config["default_planning_pipeline"],
            "ompl": moveit_config["ompl"],
        },
        {"use_sim_time": LaunchConfiguration("use_sim_time")},
    ]

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "use_sim_time", default_value="true",
                description="Use the /clock topic published by Gazebo.",
            ),
            Node(
                package="rviz2",
                executable="rviz2",
                name="rviz2",
                output="log",
                arguments=["-d", rviz_config],
                parameters=rviz_params,
            ),
        ]
    )
