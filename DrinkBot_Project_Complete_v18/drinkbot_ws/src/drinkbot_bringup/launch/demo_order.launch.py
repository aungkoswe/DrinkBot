#!/usr/bin/env python3
"""Send one demo beverage order through MenuOS.

Run AFTER the simulation is up:
    ros2 launch drinkbot_bringup sim.launch.py
    ros2 launch drinkbot_bringup demo_order.launch.py
    ros2 launch drinkbot_bringup demo_order.launch.py \
        recipe:=citrus_cooler size_scale:=0.5

Equivalent manual command:
    ros2 service call /menuos/create_order drinkbot_msgs/srv/CreateOrder \
        "{recipe_id: classic_milk_tea, size_scale: 1.0}"

v16: the YAML payload is built with OpaqueFunction and passed to
``ros2 service call`` as ONE argv element. The old version passed the
payload as five separate cmd elements (an opening brace fragment, the
recipe, a middle fragment, the size, a closing brace), so launch split
them into six arguments and ``ros2`` died with "error: unrecognized
arguments: classic_milk_tea , size_scale: 1.0 }" (exit code 2) before
the service call was ever made.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, \
    OpaqueFunction, TimerAction
from launch.substitutions import LaunchConfiguration


def _setup(context):
    recipe = LaunchConfiguration("recipe").perform(context).strip()
    size = LaunchConfiguration("size_scale").perform(context).strip()

    # One single argv element for the YAML request payload.
    payload = "{{recipe_id: {}, size_scale: {}}}".format(recipe, size)

    order_call = TimerAction(
        period=3.0,
        actions=[
            ExecuteProcess(
                cmd=[
                    "ros2", "service", "call", "/menuos/create_order",
                    "drinkbot_msgs/srv/CreateOrder", payload,
                ],
                output="screen",
            )
        ],
    )
    return [order_call]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument("recipe", default_value="classic_milk_tea",
                                  description="Recipe id from recipes.yaml."),
            DeclareLaunchArgument("size_scale", default_value="1.0",
                                  description="0.5 small / 1.0 regular / 1.5 large."),
            OpaqueFunction(function=_setup),
        ]
    )
