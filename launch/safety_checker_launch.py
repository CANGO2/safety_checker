#!/usr/bin/env python3

import os

from ament_index_python import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import LoadComposableNodes, Node, SetParameter
from launch_ros.descriptions import ComposableNode


def generate_launch_description():

    remappable_topics = [
        DeclareLaunchArgument("input_topic", default_value="~/input"),
        DeclareLaunchArgument("output_topic", default_value="~/output"),
    ]

    args = [
        DeclareLaunchArgument("name", default_value="safety_checker", description="node name"),
        DeclareLaunchArgument("namespace", default_value="", description="node namespace"),
        DeclareLaunchArgument("params", default_value=os.path.join(get_package_share_directory("safety_checker"), "config", "params.yml"), description="path to parameter file"),
        DeclareLaunchArgument("log_level", default_value="info", description="ROS logging level (debug, info, warn, error, fatal)"),
        DeclareLaunchArgument("use_sim_time", default_value="false", description="use simulation clock"),
        DeclareLaunchArgument("use_composition", default_value="true", description="load into an existing component container"),
        DeclareLaunchArgument("container_name", default_value="/perception_container", description="target component container"),
        *remappable_topics,
    ]

    nodes = [
        LoadComposableNodes(
            condition=IfCondition(LaunchConfiguration("use_composition")),
            target_container=LaunchConfiguration("container_name"),
            composable_node_descriptions=[
                ComposableNode(
                    package="safety_checker",
                    plugin="ObstacleSafetyNode",
                    namespace=LaunchConfiguration("namespace"),
                    name=LaunchConfiguration("name"),
                    parameters=[
                        LaunchConfiguration("params"),
                        {"use_sim_time": LaunchConfiguration("use_sim_time")},
                    ],
                    remappings=[(la.default_value[0].text, LaunchConfiguration(la.name)) for la in remappable_topics],
                    extra_arguments=[{"use_intra_process_comms": True}],
                )
            ],
        ),
        Node(
            condition=UnlessCondition(LaunchConfiguration("use_composition")),
            package="safety_checker",
            executable="safety_checker",
            namespace=LaunchConfiguration("namespace"),
            name=LaunchConfiguration("name"),
            parameters=[LaunchConfiguration("params")],
            arguments=["--ros-args", "--log-level", LaunchConfiguration("log_level")],
            remappings=[(la.default_value[0].text, LaunchConfiguration(la.name)) for la in remappable_topics],
            output="screen",
            emulate_tty=True,
        )
    ]

    return LaunchDescription([
        *args,
        SetParameter("use_sim_time", LaunchConfiguration("use_sim_time")),
        *nodes,
    ])
