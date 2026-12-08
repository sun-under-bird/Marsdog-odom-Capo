"""Launch the LowState adapter, CAPO, and optional ROS velocity relay."""
import os

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, RegisterEventHandler
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    config = LaunchConfiguration("config")
    bridge = Node(executable=LaunchConfiguration("bridge_executable"),
                  name="marsdog_lowstate_bridge", output="screen",
                  parameters=[config, {"sdk_path": LaunchConfiguration("sdk_path"),
                      "dds_domain": ParameterValue(LaunchConfiguration("dds_domain"), value_type=int),
                      "local_state_socket": ParameterValue(LaunchConfiguration("local_state_socket"), value_type=str),
                      "startup_timeout_s": ParameterValue(LaunchConfiguration("startup_timeout_s"), value_type=float)}])
    estimator = Node(package="fusion_estimator", executable="fusion_estimator_node",
                     name="fusion_estimator_node", output="screen", parameters=[config],
                     additional_env={"CAPO_PARAMS_FILE": config})
    relay = Node(executable=LaunchConfiguration("command_relay_executable"),
                 name="marsdog_cmd_vel_relay", output="screen",
                 condition=IfCondition(LaunchConfiguration("enable_command_relay")),
                 parameters=[{"socket_path": ParameterValue(LaunchConfiguration("command_socket"), value_type=str)}])
    return LaunchDescription([
        DeclareLaunchArgument("enable_command_relay", default_value="false"),
        DeclareLaunchArgument("command_relay_executable", default_value=os.path.join(
            get_package_prefix("fusion_estimator"), "lib", "fusion_estimator", "marsdog_cmd_vel_relay.py")),
        DeclareLaunchArgument("command_socket", default_value=""),
        DeclareLaunchArgument("sdk_path", default_value="", description="Unpacked Marsdog SDK root (contains sdk/ directory)"),
        DeclareLaunchArgument("dds_domain", default_value="42"),
        DeclareLaunchArgument("bridge_executable", default_value=os.path.join(
            get_package_prefix("fusion_estimator"), "lib", "fusion_estimator", "marsdog_lowstate_bridge.py")),
        DeclareLaunchArgument("startup_timeout_s", default_value="20.0"),
        DeclareLaunchArgument("local_state_socket", default_value="",
                              description="Optional same-host LowState datagram socket"),
        DeclareLaunchArgument("config", default_value=os.path.join(
            get_package_share_directory("fusion_estimator"), "config", "marsdog_hardware.yaml")),
        *[RegisterEventHandler(OnProcessExit(target_action=node, on_exit=[
            EmitEvent(event=Shutdown(reason="CAPO or LowState bridge exited; restart both together"))]))
          for node in (bridge, estimator)],
        bridge, estimator, relay,
    ])
