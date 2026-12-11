import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, IncludeLaunchDescription
from launch.actions import RegisterEventHandler
from launch.conditions import IfCondition, UnlessCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    config = os.path.join(get_package_share_directory("fpv_kursova"), "config")
    params = os.path.join(config, "kursova_params.yaml")
    arg = LaunchConfiguration
    sim_time = ParameterValue(arg("use_sim_time"), value_type=bool)
    margin = ParameterValue(arg("safe_margin"), value_type=float)

    slam = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory("slam_toolbox"), "launch", "online_async_launch.py")),
        condition=UnlessCondition(arg("use_mock_map")),
        launch_arguments={
            "slam_params_file": os.path.join(config, "slam_toolbox.yaml"),
            "use_sim_time": arg("use_sim_time"),
            "autostart": "true",
        }.items(),
    )
    mock_map = Node(
        package="fpv_kursova", executable="mock_map", name="mock_map_node", output="screen",
        condition=IfCondition(arg("use_mock_map")), parameters=[{"use_sim_time": sim_time}],
    )
    planner = Node(
        package="fpv_kursova", executable="planner", name="planner_node", output="screen",
        parameters=[params, {"use_sim_time": sim_time, "safe_margin": margin}],
    )
    flight = Node(
        package="fpv_kursova", executable="flight_target", name="flight_test", output="screen",
        parameters=[params, {
            "use_sim_time": sim_time,
            "safe_margin": margin,
            "takeoff_altitude": ParameterValue(arg("takeoff_altitude"), value_type=float),
            "scenario": arg("scenario"),
            "results_dir": arg("results_dir"),
            "require_scan_tf": ParameterValue(
                PythonExpression(["'", arg("use_mock_map"), "' != 'true'"]), value_type=bool),
        }],
    )
    stop_all = RegisterEventHandler(OnProcessExit(
        target_action=flight, on_exit=[EmitEvent(event=Shutdown(reason="mission finished"))]))

    return LaunchDescription([
        DeclareLaunchArgument("use_mock_map", default_value="false"),
        DeclareLaunchArgument("use_sim_time", default_value="true"),
        DeclareLaunchArgument("safe_margin", default_value="0.7"),
        DeclareLaunchArgument("takeoff_altitude", default_value="1.5"),
        DeclareLaunchArgument("scenario", default_value="default",
                              description="мітка сценарію в CSV: t2, t3, t4, t5, t6"),
        DeclareLaunchArgument("results_dir", default_value="results"),
        slam, mock_map, planner, flight, stop_all,
    ])
