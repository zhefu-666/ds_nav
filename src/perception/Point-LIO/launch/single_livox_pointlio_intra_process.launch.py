# Modified by DS-Nav contributors from Walker152/navi_minco_bit @ 8288b752. See UPSTREAM.md.
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument("sensor_source", default_value="hardware",
                                  choices=["hardware", "simulated"]),
            DeclareLaunchArgument("pointlio_params_file", default_value=PathJoinSubstitution(
                [FindPackageShare("point_lio"), "config", "mid360.yaml"])),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    PathJoinSubstitution(
                        [
                            FindPackageShare("point_lio"),
                            "launch",
                            "livox_pointlio_intra_process.launch.py",
                        ]
                    )
                ),
                launch_arguments={
                    "driver_params_file": PathJoinSubstitution(
                        [
                            FindPackageShare("livox_ros_driver2"),
                            "config",
                            "single_MID360_component.yaml",
                        ]
                    ),
                    "pointlio_params_file": LaunchConfiguration("pointlio_params_file"),
                    "sensor_source": LaunchConfiguration("sensor_source"),
                    "pointlio_imu_topic": "livox/imu",
                    "use_intra_process": "true",
                    "container_name": "livox_pointlio_container",
                    "log_level": "info",
                }.items(),
            )
        ]
    )
