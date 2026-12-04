# launch/mission.launch.py
import os

from launch_ros.actions import Node
from launch import LaunchDescription
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration as LC
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from ament_index_python.packages import get_package_share_directory as pkg
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():
    lab2 = pkg('trsa_lab2')
    lab3 = pkg('trsa_lab3')
    root = os.path.expanduser('~/trsa_lab2')
    defaults = {
        'params_file'   : '', 
        'run_name'      : 'run',
        'bringup'       : 'true', 
        'table_bridge'  : 'true',
        'runner'        : 'false', 
        'map'           : os.path.join(root, 'data', 'maps', 'warehouse.yaml'),
        'results_root'  : os.path.join(root, 'ros2_ws', 'src', 'trsa_lab3', 'results'),
        'tree_file'     : os.path.join(lab3, 'behavior_trees', 'main.xml'),
        'jobs_file'     : os.path.join(lab3, 'config', 'jobs.yaml'),
    }
    args = [DeclareLaunchArgument(k, default_value=v) for k, v in defaults.items()]

    bringup = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(lab2, 'launch', 'bringup.launch.py')),
        launch_arguments={
            'mode': 'localization', 'map': LC('map'), 'use_ekf': 'false',
            'odometry_source': 'wheel', 'navigation': 'true',
            'params_file': LC('params_file'),
        }.items(),
        condition=IfCondition(LC('bringup')))

    table_bridge = Node(
        package='ros_gz_bridge', executable='parameter_bridge', output='screen',
        arguments=['/world/amazon_warehouse/pose/info@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V'],
        condition=IfCondition(LC('table_bridge')))

    runner = Node(
        package='trsa_lab3', executable='mission_runner', output='screen',
        parameters=[os.path.join(lab3, 'config', 'mission.yaml'), {
            'tree_file': LC('tree_file'), 'jobs_file': LC('jobs_file'),
            'run_name': LC('run_name'), 'results_root': LC('results_root'),
            'nav2_params_file': LC('params_file'),
        }],
        condition=IfCondition(LC('runner')))

    return LaunchDescription(args + [bringup, table_bridge, runner])