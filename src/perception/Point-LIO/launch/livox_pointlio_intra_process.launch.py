# Modified by DS-Nav contributors from Walker152/navi_minco_bit @ 8288b752. See UPSTREAM.md.
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import ComposableNodeContainer
from launch_ros.descriptions import ComposableNode
from launch_ros.parameter_descriptions import ParameterFile, ParameterValue
from launch_ros.substitutions import FindPackageShare


def create_container(context):
    driver_params_file = LaunchConfiguration("driver_params_file")
    pointlio_params_file = LaunchConfiguration("pointlio_params_file")
    use_intra_process = LaunchConfiguration("use_intra_process")
    container_name = LaunchConfiguration("container_name")
    log_level = LaunchConfiguration("log_level")
    pointlio_imu_topic = LaunchConfiguration("pointlio_imu_topic")
    sensor_source = LaunchConfiguration("sensor_source")
    intra_process_value = ParameterValue(use_intra_process, value_type=bool)

    simulated = sensor_source.perform(context) == "simulated"
    components = []
    if not simulated:
        components.append(ComposableNode(
            package="livox_ros_driver2",
            plugin="livox_ros::DriverNode",
            name="livox_driver_node",
            parameters=[ParameterFile(driver_params_file, allow_substs=True)],
            extra_arguments=[{"use_intra_process_comms": intra_process_value}],
        ))

    lio_overrides = {"common.imu_topic": pointlio_imu_topic}
    if simulated:
        lio_overrides["use_sim_time"] = True
    if LaunchConfiguration("mapping_pcd").perform(context) == "true":
        lio_overrides["pcd_save.pcd_save_en"] = True
        lio_overrides["publish.scan_publish_en"] = True

    components.append(ComposableNode(
        package="point_lio",
        plugin="point_lio::LaserMappingNode",
        name="laserMapping",
        parameters=[pointlio_params_file, lio_overrides],
        extra_arguments=[{"use_intra_process_comms": intra_process_value}],
    ))

    return [ComposableNodeContainer(
        name=container_name,
        namespace="",
        package="rclcpp_components",
        executable="component_container_mt",
        output="screen",
        arguments=["--ros-args", "--log-level", log_level],
        composable_node_descriptions=components,
    )]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "driver_params_file",
                default_value=PathJoinSubstitution(
                    [
                        FindPackageShare("livox_ros_driver2"),
                        "config",
                        "mixed_MID360_component.yaml",
                    ]
                ),
                description="ROS2 parameter yaml for livox_ros_driver2 DriverNode.",
            ),
            DeclareLaunchArgument(
                "pointlio_params_file",
                default_value=PathJoinSubstitution(
                    [FindPackageShare("point_lio"), "config", "mid360.yaml"]
                ),
                description="Point-LIO parameter yaml.",
            ),
            DeclareLaunchArgument("use_intra_process", default_value="true"),
            DeclareLaunchArgument(
                "container_name",
                default_value="livox_pointlio_container",
            ),
            DeclareLaunchArgument("log_level", default_value="info"),
            DeclareLaunchArgument(
                "sensor_source",
                default_value="hardware",
                choices=["hardware", "simulated"],
                description="Load the hardware driver or use ROS topics supplied by the simulator.",
            ),
            DeclareLaunchArgument(
                "pointlio_imu_topic",
                default_value="livox/imu_192_168_25_100",
            ),
            DeclareLaunchArgument("mapping_pcd", default_value="false", choices=["true", "false"]),
            OpaqueFunction(function=create_container),
        ]
    )
