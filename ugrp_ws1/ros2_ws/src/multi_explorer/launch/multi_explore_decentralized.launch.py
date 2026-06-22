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
from launch.actions import (IncludeLaunchDescription, TimerAction, DeclareLaunchArgument,
                            RegisterEventHandler, EmitEvent)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch.launch_description_sources import PythonLaunchDescriptionSource
from ament_index_python.packages import get_package_share_directory
import os

PKG    = 'multi_explorer'
NS_ALL = ['tb3_0', 'tb3_1', 'tb3_2', 'tb3_3']   # 전체 로봇 자산(보존)
N_ROBOTS = 4                                    # ★ 활성 로봇 수 토글(3↔4). 노드 NUM_ROBOTS 도 같이 맞출 것
NS     = NS_ALL[:N_ROBOTS]
CONFIG = os.path.join(get_package_share_directory(PKG), 'config')
MAPS_SRC = '/ros2_ws/src/multi_explorer/maps'   # sim 은 소스 maps 디렉토리 사용(DEFAULT_MAP_YAML 과 동일)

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

# 컨트롤러(FollowPath) 파라미터는 config/nav2_tb3_*.yaml 한 곳에서 관리한다 (현재 MPPI).
# 예전엔 dwb_params(ns) 로 yaml 을 런타임 덮어썼으나, 단일 소스로 정리하며 제거함.
# (controller 노드는 이제 parameters=[yaml] 만 받는다.)

def nav2_nodes(ns):
    yaml = os.path.join(CONFIG, f'nav2_{ns}.yaml')
    nodes = []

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

    # ── CLI 인자 (Phase 1 실험 자동화) ──
    ld.add_action(DeclareLaunchArgument('kmeans_seed', default_value='42'))
    ld.add_action(DeclareLaunchArgument('run_id', default_value=''))
    ld.add_action(DeclareLaunchArgument('allocation_mode', default_value=''))  # ''→yaml, 'vlm'/'heuristic'
    ld.add_action(DeclareLaunchArgument(
        'scenario_config',
        default_value=os.path.join(CONFIG, 'scenario_tasks.yaml'),
        description='task allocation 시나리오 파라미터 yaml'))
    ld.add_action(DeclareLaunchArgument(
        'map_yaml',
        default_value=os.path.join(MAPS_SRC, 'simple_open.yaml'),
        description='virtual_simulator GT 맵 (기본=단순 개방맵; house2 는 turtlebot3_house2.yaml)'))

    # ── 시뮬레이터 ──
    ld.add_action(Node(
        package=PKG, executable='virtual_simulator',
        name='virtual_simulator', output='screen',
        parameters=[{
            'use_sim_time': False,
            'scenario_config': LaunchConfiguration('scenario_config'),
            'map_yaml': LaunchConfiguration('map_yaml'),
        }]))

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
                'num_robots': N_ROBOTS,
                'kmeans_seed': ParameterValue(LaunchConfiguration('kmeans_seed'), value_type=str),
                'scenario_config': LaunchConfiguration('scenario_config'),
            }])]))

    # coordinator (랑데뷰 타이밍만)
    ld.add_action(TimerAction(period=6.0, actions=[Node(
        package=PKG, executable='coordinator_node',
        name='coordinator_node', output='screen',
        parameters=[{'use_sim_time': True}])]))

    # task_manager (중앙 합동 task 할당기 — 랑데부 완료 시 1회 호출)
    ld.add_action(TimerAction(period=6.0, actions=[Node(
        package=PKG, executable='task_manager_node',
        name='task_manager_node', output='screen',
        parameters=[{
            'use_sim_time': True,
            'num_robots': N_ROBOTS,
            'scenario_config': LaunchConfiguration('scenario_config'),
            'allocation_mode': LaunchConfiguration('allocation_mode'),
            'run_id': LaunchConfiguration('run_id'),
        }])]))

    # visualizer (PC 모니터링) — 탐사 종료 시 self-shutdown → 아래 핸들러가 launch 전체 종료
    viz_node = Node(
        package=PKG, executable='visualizer_node',
        name='visualizer_node', output='screen',
        parameters=[{
            'use_sim_time': True,
            'run_id': LaunchConfiguration('run_id'),
        }])
    ld.add_action(TimerAction(period=6.0, actions=[viz_node]))
    # visualizer 종료(탐사 완료) → launch 전체 shutdown
    ld.add_action(RegisterEventHandler(OnProcessExit(
        target_action=viz_node, on_exit=[EmitEvent(event=Shutdown())])))

    return ld
