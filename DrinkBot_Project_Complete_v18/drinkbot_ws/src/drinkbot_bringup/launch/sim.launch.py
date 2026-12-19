#!/usr/bin/env python3
"""One-command DrinkBot simulation (Gazebo Classic 11 + ROS 2 Humble).

Starts, in order:
  1. gzserver + optional gzclient with the drinkstation world
  2. robot_state_publisher + spawn_entity (arm enters Gazebo with
     gazebo_ros2_control inside)
  3. ros2_control spawners (joint_state_broadcaster, arm_controller,
     gripper_controller)
  4. move_group (MoveIt 2, OMPL)
  5. Dispensing System, Robotic Arm System, MenuOS nodes
  6. optional RViz (MoveIt planning panel)
  7. optional demo order via /menuos/create_order

Examples:
    ros2 launch drinkbot_bringup sim.launch.py
    ros2 launch drinkbot_bringup sim.launch.py gui:=false rviz:=true
    ros2 launch drinkbot_bringup sim.launch.py demo_order:=true
"""

import os

from ament_index_python.packages import (
    PackageNotFoundError,
    get_package_share_directory,
)
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    SetEnvironmentVariable,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue as ParameterValueROS


def generate_launch_description():
    pkg_bringup = get_package_share_directory("drinkbot_bringup")
    pkg_description = get_package_share_directory("drinkbot_description")
    pkg_moveit = get_package_share_directory("drinkbot_moveit_config")

    # v12 physics grasp: make libgrasp_manager.so (drinkbot_gazebo_grasp)
    # visible to gzserver. Prepend our path, so user-provided
    # GAZEBO_PLUGIN_PATH entries keep working.
    grasp_plugin_dir = ""
    try:
        grasp_plugin_dir = os.path.join(
            get_package_share_directory("drinkbot_gazebo_grasp"), "lib")
    except PackageNotFoundError:
        pass  # plugin package not built: arm_system degrades to MoveIt-only grasp

    gui = LaunchConfiguration("gui")
    rviz = LaunchConfiguration("rviz")
    demo_order = LaunchConfiguration("demo_order")
    use_sim_time = {"use_sim_time": True}

    world_path = os.path.join(pkg_bringup, "worlds", "drinkstation.world")
    urdf_path = os.path.join(pkg_description, "urdf", "drinkbot.urdf.xacro")

    robot_description = {
        "robot_description": ParameterValueROS(
            Command(["xacro ", urdf_path, " use_sim:=true"]),
            value_type=str,
        )
    }

    # ---------------- 1) Gazebo ----------------
    gazebo_server = ExecuteProcess(
        cmd=[
            "gzserver", "--verbose", "-r",
            "-s", "libgazebo_ros_init.so",
            "-s", "libgazebo_ros_factory.so",
            world_path,
        ],
        output="screen",
    )
    gazebo_client = ExecuteProcess(
        cmd=["gzclient"],
        output="screen",
        condition=IfCondition(gui),
    )

    # ---------------- 2) robot model + spawn ----------------
    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        parameters=[robot_description, use_sim_time],
        output="screen",
    )

    spawn_entity = Node(
        package="gazebo_ros",
        executable="spawn_entity.py",
        arguments=[
            "-topic", "robot_description",
            "-entity", "drinkbot",
            "-x", "0", "-y", "0", "-z", "0",
        ],
        output="screen",
    )

    # ---------------- 3) controllers ----------------
    # --controller-manager-timeout 60: fail loudly instead of retrying
    # forever if the controller manager never comes up (slow VMs).
    jsp_spawner = Node(
        package="controller_manager", executable="spawner",
        arguments=["--controller-manager-timeout", "60",
                   "joint_state_broadcaster"], output="screen")
    arm_spawner = Node(
        package="controller_manager", executable="spawner",
        arguments=["--controller-manager-timeout", "60",
                   "arm_controller"], output="screen")
    gripper_spawner = Node(
        package="controller_manager", executable="spawner",
        arguments=["--controller-manager-timeout", "60",
                   "gripper_controller"], output="screen")

    # ---------------- 4) MoveIt 2 ----------------
    move_group = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_moveit, "launch", "move_group.launch.py")),
        launch_arguments={"use_sim_time": "true"}.items(),
    )

    # ---------------- 5) application nodes ----------------
    ds_node = Node(
        package="drinkbot_ds", executable="ds_controller",
        name="ds_controller",
        parameters=[
            os.path.join(pkg_bringup, "config", "ds_params.yaml"),
            use_sim_time,
        ],
        output="screen",
    )
    arm_node = Node(
        package="drinkbot_arm", executable="arm_system",
        name="arm_system",
        parameters=[
            os.path.join(pkg_bringup, "config", "station.yaml"),
            use_sim_time,
        ],
        output="screen",
    )
    menuos_node = Node(
        package="drinkbot_menuos", executable="menuos",
        name="menuos",
        parameters=[
            os.path.join(pkg_bringup, "config", "recipes.yaml"),
            use_sim_time,
        ],
        output="screen",
    )

    # ---------------- 6) RViz ----------------
    rviz_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_moveit, "launch", "moveit_rviz.launch.py")),
        launch_arguments={"use_sim_time": "true"}.items(),
        condition=IfCondition(rviz),
    )

    # ---------------- 7) demo order ----------------
    demo_order_call = TimerAction(
        period=18.0,
        actions=[
            ExecuteProcess(
                cmd=[
                    "ros2", "service", "call", "/menuos/create_order",
                    "drinkbot_msgs/srv/CreateOrder",
                    "{recipe_id: classic_milk_tea, size_scale: 1.0}",
                ],
                output="screen",
                condition=IfCondition(demo_order),
            )
        ],
    )

    launch_actions = [
            DeclareLaunchArgument("gui", default_value="true",
                                  description="Start gzclient (GUI) alongside gzserver."),
            DeclareLaunchArgument("rviz", default_value="true",
                                  description="Start RViz with the MoveIt panel."),
            DeclareLaunchArgument("demo_order", default_value="false",
                                  description="Send one demo order ~18 s after launch."),
            DeclareLaunchArgument("use_sim_time", default_value="true"),

            gazebo_server,
            gazebo_client,
            robot_state_publisher,

            TimerAction(period=3.0, actions=[spawn_entity]),
            TimerAction(period=5.0, actions=[jsp_spawner]),
            TimerAction(period=6.0, actions=[arm_spawner]),
            TimerAction(period=6.5, actions=[gripper_spawner]),
            TimerAction(period=7.5, actions=[move_group]),
            TimerAction(period=9.0, actions=[ds_node]),
            TimerAction(period=9.5, actions=[arm_node]),
            TimerAction(period=10.0, actions=[menuos_node]),
            TimerAction(period=11.0, actions=[rviz_launch]),
            demo_order_call,
    ]
    if grasp_plugin_dir:
        existing = os.environ.get("GAZEBO_PLUGIN_PATH", "")
        launch_actions.insert(0, SetEnvironmentVariable(
            "GAZEBO_PLUGIN_PATH",
            grasp_plugin_dir + (":" + existing if existing else "")))
    return LaunchDescription(launch_actions)
