"""
launch/multi_explore_decentralized.launch.py

Decentralized 탐색 시스템 launch:
- virtual_simulator (시뮬레이터)
- map→odom static TF × 3 (slam_toolbox 대체, GT 정렬)
- nav2 × 3
- robot_agent_node × 3 (각 로봇 독립 탐색)
- coordinator_node × 1 (랑데뷰 타이밍만)
- visualizer_node × 1 (PC 모니터링)
"""
from launch import LaunchDescription
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch.actions import IncludeLaunchDescription, TimerAction, DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch.launch_description_sources import PythonLaunchDescriptionSource
from ament_index_python.packages import get_package_share_directory
import os

PKG    = 'multi_explorer'
NS     = ['tb3_0', 'tb3_1', 'tb3_2']
CONFIG = os.path.join(get_package_share_directory(PKG), 'config')

# TB3 burger URDF (xacro) — RViz RobotModel(메쉬 "스킨") 용. base_scan 은 virtual_simulator
# 가 이미 base_footprint→base_scan TF 를 publish 하므로 제거(TF 충돌 방지). 바퀴
# continuous→fixed 로 바꿔 joint_state_publisher 없이 렌더. 실패 시 None → RSP 생략.
URDF_XACRO = '/opt/ros/humble/share/turtlebot3_description/urdf/turtlebot3_burger.urdf'


def _robot_description(ns):
    try:
        import xacro
        import xml.etree.ElementTree as ET
        doc = xacro.process_file(URDF_XACRO, mappings={'namespace': f'{ns}/'})
        root = ET.fromstring(doc.toxml())
        for joint in list(root.findall('joint')):
            child = joint.find('child')
            if child is not None and child.get('link') == f'{ns}/base_scan':
                root.remove(joint)
        for link in list(root.findall('link')):
            if link.get('name') == f'{ns}/base_scan':
                root.remove(link)
        for joint in root.findall('joint'):
            if joint.get('type') == 'continuous':
                joint.set('type', 'fixed')
        return ET.tostring(root, encoding='unicode')
    except Exception as exc:
        print(f'[launch] {ns} robot_description 생성 실패 → RobotModel 생략: {exc}')
        return None

DWB_CRITICS = ['RotateToGoal', 'Oscillation', 'BaseObstacle',
               'GoalAlign', 'PathAlign', 'PathDist', 'GoalDist']

def dwb_params(ns):
    return {
        'FollowPath.plugin': 'dwb_core::DWBLocalPlanner',
        'FollowPath.critics': DWB_CRITICS,
        'FollowPath.min_vel_x': 0.0,
        'FollowPath.max_vel_x': 0.26,
        'FollowPath.max_vel_y': 0.0,
        'FollowPath.max_vel_theta': 1.0,
        'FollowPath.min_speed_xy': 0.0,
        'FollowPath.max_speed_xy': 0.26,
        'FollowPath.min_speed_theta': 0.0,
        'FollowPath.acc_lim_x': 2.5,
        'FollowPath.acc_lim_y': 0.0,
        'FollowPath.acc_lim_theta': 3.2,
        'FollowPath.decel_lim_x': -2.5,
        'FollowPath.decel_lim_y': 0.0,
        'FollowPath.decel_lim_theta': -3.2,
        'FollowPath.vx_samples': 20,
        'FollowPath.vy_samples': 5,
        'FollowPath.vtheta_samples': 20,
        'FollowPath.sim_time': 1.7,
        'FollowPath.linear_granularity': 0.05,
        'FollowPath.angular_granularity': 0.025,
        'FollowPath.transform_tolerance': 0.2,
        'FollowPath.xy_goal_tolerance': 0.25,
        'FollowPath.trans_stopped_velocity': 0.25,
        'FollowPath.short_circuit_trajectory_evaluation': True,
        'FollowPath.stateful': True,
        'FollowPath.BaseObstacle.scale': 0.02,
        'FollowPath.PathAlign.scale': 32.0,
        'FollowPath.PathAlign.forward_point_distance': 0.1,
        'FollowPath.GoalAlign.scale': 24.0,
        'FollowPath.GoalAlign.forward_point_distance': 0.1,
        'FollowPath.PathDist.scale': 32.0,
        'FollowPath.GoalDist.scale': 24.0,
        'FollowPath.RotateToGoal.scale': 32.0,
        'FollowPath.RotateToGoal.slowing_factor': 5.0,
        'FollowPath.RotateToGoal.lookahead_time': -1.0,
    }

def nav2_nodes(ns):
    yaml = os.path.join(CONFIG, f'nav2_{ns}.yaml')
    nodes = []

    nodes.append(Node(
        package='nav2_controller',
        executable='controller_server',
        name='controller_server',
        namespace=ns, output='screen',
        parameters=[yaml, dwb_params(ns)],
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

    # ── CLI 인자 (Phase 1 실험 자동화) ──
    ld.add_action(DeclareLaunchArgument('kmeans_seed', default_value='42'))
    ld.add_action(DeclareLaunchArgument('run_id', default_value=''))

    # ── 시뮬레이터 ──
    ld.add_action(Node(
        package=PKG, executable='virtual_simulator',
        name='virtual_simulator', output='screen',
        parameters=[{'use_sim_time': False}]))

    # ── map→odom 정적 변환 × 3 (GT 정렬) ──
    # virtual_simulator 가 odom→base_footprint 를 GT world 좌표로 publish 하므로
    # map→odom 을 identity 로 고정하면 map frame = GT world = 에이전트 목표 좌표계.
    # slam_toolbox 의 드리프트하는 map→odom 을 대체한다. slam /map 은 분산 모드에서
    # 미사용(에이전트는 /oracle_local_map, Nav2 costmap 은 oracle static layer + scan).
    for ns in NS:
        ld.add_action(Node(
            package='tf2_ros', executable='static_transform_publisher',
            name=f'map_odom_static_{ns}', output='screen',
            arguments=['0', '0', '0', '0', '0', '0', 'map', f'{ns}/odom'],
            parameters=[{'use_sim_time': True}]))

    # ── robot_state_publisher × 3 (RViz RobotModel = TB3 메쉬 "스킨") ──
    # virtual sim 은 2D라 원래 RSP 가 없다. namespace 치환한 URDF 로 메쉬 + 링크 TF
    # (base_footprint→base_link→바퀴/캐스터/imu) 를 publish. base_scan 은 sim 소유 유지.
    for ns in NS:
        desc = _robot_description(ns)
        if desc is None:
            continue
        ld.add_action(Node(
            package='robot_state_publisher', executable='robot_state_publisher',
            name='robot_state_publisher', namespace=ns, output='screen',
            parameters=[{'robot_description': desc, 'use_sim_time': True}],
            remappings=[('tf', '/tf'), ('tf_static', '/tf_static')]))

    # ── Nav2 × 3 ──
    for ns in NS:
        for node in nav2_nodes(ns):
            ld.add_action(TimerAction(period=4.0, actions=[node]))

    # ── Decentralized 탐색 노드 ──
    # robot_agent_node × 3 (기존 explorer_node + map_merger_node 대체)
    for i, ns in enumerate(NS):
        ld.add_action(TimerAction(period=6.0, actions=[Node(
            package=PKG, executable='robot_agent_node',
            name=f'robot_agent_{i}', output='screen',
            parameters=[{
                'use_sim_time': True,
                'robot_id': i,
                'robot_ns': ns,
                'num_robots': 3,
                'kmeans_seed': ParameterValue(LaunchConfiguration('kmeans_seed'), value_type=str),
            }])]))

    # coordinator (랑데뷰 타이밍만)
    ld.add_action(TimerAction(period=6.0, actions=[Node(
        package=PKG, executable='coordinator_node',
        name='coordinator_node', output='screen',
        parameters=[{'use_sim_time': True}])]))

    # visualizer (PC 모니터링)
    ld.add_action(TimerAction(period=6.0, actions=[Node(
        package=PKG, executable='visualizer_node',
        name='visualizer_node', output='screen',
        parameters=[{
            'use_sim_time': True,
            'run_id': LaunchConfiguration('run_id'),
        }])]))

    return ld
