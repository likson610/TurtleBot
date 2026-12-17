import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _nodes(context):
    share = get_package_share_directory('wifi_mapping')
    arg = lambda name: LaunchConfiguration(name).perform(context)  # noqa: E731
    is_true = lambda name: arg(name).lower() in ('true', '1', 'yes')  # noqa: E731
    heatmap_params = [arg('heatmap_params')]
    if arg('target_ssid'):
        heatmap_params.append({'target_ssid': arg('target_ssid')})

    nodes = [Node(package='wifi_mapping', executable='wifi_heatmap', name='wifi_heatmap_node',
                  output='screen', emulate_tty=True, parameters=heatmap_params)]
    if is_true('scanner'):
        nodes.append(Node(package='wifi_mapping', executable='wifi_scanner', name='wifi_scanner_node',
                          output='screen', emulate_tty=True, parameters=[arg('scanner_params')]))
    if is_true('rviz'):
        nodes.append(Node(package='rviz2', executable='rviz2', name='rviz2_wifi',
                          arguments=['-d', os.path.join(share, 'rviz', 'wifi_heatmap.rviz')]))
    return nodes


def generate_launch_description():
    share = get_package_share_directory('wifi_mapping')
    return LaunchDescription([
        DeclareLaunchArgument('scanner', default_value='true',
                              description='false = tylko heatmapa (skan z innego źródła)'),
        DeclareLaunchArgument('rviz', default_value='false'),
        DeclareLaunchArgument('target_ssid', default_value='',
                              description='nadpisuje target_ssid z wifi_heatmap_params.yaml'),
        DeclareLaunchArgument('scanner_params',
                              default_value=os.path.join(share, 'config', 'wifi_scanner_params.yaml')),
        DeclareLaunchArgument('heatmap_params',
                              default_value=os.path.join(share, 'config', 'wifi_heatmap_params.yaml')),
        OpaqueFunction(function=_nodes),
    ])
