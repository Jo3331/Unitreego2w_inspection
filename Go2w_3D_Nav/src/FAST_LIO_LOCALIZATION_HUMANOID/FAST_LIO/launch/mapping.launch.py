import os.path

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch.conditions import IfCondition

from launch_ros.actions import Node


def generate_launch_description():
    package_path = get_package_share_directory("fast_lio")
    default_config_path = os.path.join(package_path, "config")
    default_rviz_config_path = os.path.join(package_path, "rviz", "fastlio.rviz")

    declare_use_sim_time_cmd = DeclareLaunchArgument(
        "use_sim_time", default_value="false"
    )
    declare_config_path_cmd = DeclareLaunchArgument(
        "config_path", default_value=default_config_path
    )
    declare_config_file_cmd = DeclareLaunchArgument(
        "config_file", default_value="mid360.yaml"
    )
    declare_rviz_cmd = DeclareLaunchArgument(
        "rviz", default_value="true"
    )
    declare_rviz_config_path_cmd = DeclareLaunchArgument(
        "rviz_cfg", default_value=default_rviz_config_path
    )
    declare_pcd_save_cmd = DeclareLaunchArgument(
        "pcd_save_en", default_value="false"
    )

    def to_bool(s):
        return s.lower() in ["true", "1", "yes", "on"]

    def launch_setup(context):
        use_sim_time = LaunchConfiguration("use_sim_time").perform(context)
        config_path = LaunchConfiguration("config_path").perform(context)
        config_file = LaunchConfiguration("config_file").perform(context)
        rviz_use = LaunchConfiguration("rviz").perform(context)
        rviz_cfg = LaunchConfiguration("rviz_cfg").perform(context)
        pcd_save_en = LaunchConfiguration("pcd_save_en").perform(context)

        fast_lio_node = Node(
            package="fast_lio",
            executable="fastlio_mapping",
            parameters=[
                os.path.join(config_path, config_file),
                {"use_sim_time": to_bool(use_sim_time)},
                {"pcd_save.pcd_save_en": to_bool(pcd_save_en)},
            ],
            output="screen",
        )
        rviz_node = Node(
            package="rviz2",
            executable="rviz2",
            arguments=["-d", rviz_cfg],
            condition=IfCondition(rviz_use),
        )
        return [fast_lio_node, rviz_node]

    ld = LaunchDescription()
    ld.add_action(declare_use_sim_time_cmd)
    ld.add_action(declare_config_path_cmd)
    ld.add_action(declare_config_file_cmd)
    ld.add_action(declare_rviz_cmd)
    ld.add_action(declare_rviz_config_path_cmd)
    ld.add_action(declare_pcd_save_cmd)
    ld.add_action(OpaqueFunction(function=launch_setup))
    return ld
