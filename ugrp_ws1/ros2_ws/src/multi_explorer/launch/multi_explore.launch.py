#탐색 노드 전체 실행
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from ament_index_python.packages import get_package_share_directory
import os

PKG    = 'multi_explorer'
NS     = ['tb3_0', 'tb3_1', 'tb3_2']
CONFIG = os.path.join(get_package_share_directory(PKG), 'config')

# 컨트롤러(FollowPath) 파라미터는 config/nav2_tb3_*.yaml 한 곳에서 관리한다 (현재 MPPI).
# 예전엔 dwb_params(ns) 로 yaml 을 런타임 덮어썼으나, 단일 소스로 정리하며 제거함.

def nav2_nodes(ns):
    yaml = os.path.join(CONFIG, f'nav2_{ns}.yaml')
    nodes = []

    # controller_server: 파라미터는 nav2_{ns}.yaml 단일 소스 (현재 MPPI)
    nodes.append(Node(
        package='nav2_controller',
        executable='controller_server',
        name='controller_server',
        namespace=ns, output='screen',
        parameters=[yaml],
        remappings=[('tf', '/tf'), ('tf_static', '/tf_static'),
                    ('cmd_vel', f'/{ns}/cmd_vel')]))

    for pkg, exe, name in [
        ('nav2_smoother',          'smoother_server',    'smoother_server'),
        ('nav2_planner',           'planner_server',     'planner_server'),
        ('nav2_behaviors',         'behavior_server',    'behavior_server'),
        ('nav2_bt_navigator',      'bt_navigator',       'bt_navigator'),
        ('nav2_waypoint_follower', 'waypoint_follower',  'waypoint_follower'),
        ('nav2_velocity_smoother', 'velocity_smoother',  'velocity_smoother'),
    ]:
        nodes.append(Node(
            package=pkg, executable=exe, name=name,
            namespace=ns, output='screen',
            parameters=[yaml],
            remappings=[('tf', '/tf'), ('tf_static', '/tf_static')]))

    nodes.append(Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_navigation',
        namespace=ns, output='screen',
        parameters=[{
            'use_sim_time': True,
            'autostart': True,
            'node_names': [
                'controller_server', 'smoother_server',
                'planner_server', 'behavior_server',
                'bt_navigator', 'waypoint_follower',
                'velocity_smoother',
            ],
        }]))
    return nodes


def generate_launch_description():
    ld = LaunchDescription()

    ld.add_action(Node(
        package=PKG, executable='virtual_simulator',
        name='virtual_simulator', output='screen',
        parameters=[{'use_sim_time': False}]))

    slam_pkg = get_package_share_directory('slam_toolbox')
    for ns in NS:
        ld.add_action(TimerAction(period=2.0, actions=[
            Node(
                package='slam_toolbox',
                executable='async_slam_toolbox_node',
                name='slam_toolbox',
                namespace=ns,
                output='screen',
                parameters=[
                    os.path.join(CONFIG, f'slam_{ns}.yaml'),
                    {'use_sim_time': True}
                ],
                remappings=[
                    ('/scan',        f'/{ns}/scan'),
                    ('/tf',          'tf'),
                    ('/tf_static',   'tf_static'),
                    ('/map',         f'/{ns}/map'),
                    ('/map_metadata', f'/{ns}/map_metadata'),
                ])]))

    for ns in NS:
        for node in nav2_nodes(ns):
            ld.add_action(TimerAction(period=4.0, actions=[node]))

    for exe, name in [
        ('map_merger_node',    'map_merger_node'),
        ('coordinator_node',   'coordinator_node'),
        ('explorer_node',      'explorer_node'),
        ('visualizer_node',    'visualizer_node'),
    ]:
        ld.add_action(TimerAction(period=6.0, actions=[Node(
            package=PKG, executable=exe, name=name,
            output='screen', parameters=[{'use_sim_time': True}])]))

    return ld
