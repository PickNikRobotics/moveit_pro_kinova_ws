# Copyright 2022 PickNik Inc.
#
# Redistribution and use in source and binary forms, with or without
# modification, are permitted provided that the conditions in the repository's
# BSD 3-Clause LICENSE file are met.


from launch import LaunchDescription
from launch_ros.actions import Node

from moveit_studio_utils_py.launch_common import (
    empty_gen,
    fail_launch_on_process_exit,
)
from moveit_studio_utils_py.system_config import (
    SystemConfigParser,
)


def generate_launch_description():
    system_config_parser = SystemConfigParser()
    controller_config = system_config_parser.get_ros2_control_config()

    protective_stop_manager_node = Node(
        package="kinova_pstop_manager",
        executable="protective_stop_manager_node",
        name="protective_stop_manager_node",
        output="both",
        parameters=[
            {
                "controllers_default_active": controller_config.get(
                    "controllers_active_at_startup", empty_gen()
                ),
                "controllers_default_not_active": controller_config.get(
                    "controllers_inactive_at_startup", empty_gen()
                ),
            }
        ],
    )

    # Protective-stop monitoring is safety-relevant, so the node is critical: if
    # it dies, fail the launch so the drivers container exits and MoveIt Pro
    # reports the crash. Otherwise the stack keeps running with nothing
    # publishing robot_fault_status, and the web UI shows its NORMAL default
    # while protective stops go unreported. on_exit=Shutdown() alone is not
    # enough: `ros2 launch` would still exit 0.
    nodes_to_launch = [
        protective_stop_manager_node,
        fail_launch_on_process_exit(protective_stop_manager_node),
    ]

    return LaunchDescription(nodes_to_launch)
