"""
simulation/scenario_loader.py

task allocation 시나리오 설정(YAML) 로딩 (순수 Python, ROS 의존 없음).
config/scenario_tasks.yaml 의 task·robot·cost·deadline·coalition 파라미터를 읽는다.
파일이 없으면 내장 기본값을 반환하므로 config 없이도 동작한다.

오픈소스 대응: setMap.m / generateTask.m 의 시나리오 정의부.
"""
import os
import copy
import yaml

DEFAULT_CONFIG_PATH = '/ros2_ws/src/multi_explorer/config/scenario_tasks.yaml'

# 파일이 없을 때 쓰는 내장 기본값 (scenario_tasks.yaml 과 일치해야 함).
_DEFAULTS = {
    'deadline': {'mode': 'mission_start'},
    'cost': {'alpha': 1.5, 'beta': 0.5, 'gamma': 1.0,
             'miss_penalty': 1000.0, 'eps': 1.0, 'expected_task_length': 60.0},
    'coalition': {'enabled': True, 'r': 0.5, 'min_duration': 0.5, 'reinforcement': False},
    'rendezvous': {'gamma': 0.5},   # 식9 위험계수 γ (cost.gamma=탐사가중 과 별개)
    'detection': {'range': 4.0},
    'battery': {'capacity': 100.0, 'drain_per_meter': 1.0, 'drain_task_per_sec': 0.5},
    'allocation': {'mode': 'heuristic'},
    'vlm': {'model': 'gemini-2.5-flash', 'location': 'us-central1', 'temperature': 0.1,
            'key_path': '/secrets/gcp_key.json', 'allow_coalition': True, 'log_responses': True},
    'capabilities': ['A', 'B', 'C'],
    'robots': {
        'max_speed': 0.26,
        'list': [
            {'id': 0, 'capability_set': ['A', 'B']},
            {'id': 1, 'capability_set': ['B', 'C']},
            {'id': 2, 'capability_set': ['A', 'C']},
        ],
    },
    'tasks': [
        {'id': 1, 'label': 'task1', 'position': [-5.84, -3.45], 'base_duration': 30,
         'deadline_mission_start': 250, 'deadline_from_discovery': 200, 'required_capability': 'A'},
        {'id': 2, 'label': 'task2', 'position': [5.66, 2.45], 'base_duration': 25,
         'deadline_mission_start': 600, 'deadline_from_discovery': 400, 'required_capability': 'B'},
        {'id': 3, 'label': 'task3', 'position': [-4.34, 3.75], 'base_duration': 20,
         'deadline_mission_start': 180, 'deadline_from_discovery': 120, 'required_capability': 'C'},
        {'id': 4, 'label': 'task4', 'position': [7.11, -4.95], 'base_duration': 15,
         'deadline_mission_start': 450, 'deadline_from_discovery': 300, 'required_capability': 'A'},
        {'id': 5, 'label': 'task5', 'position': [1.61, 4.90], 'base_duration': 10,
         'deadline_mission_start': 320, 'deadline_from_discovery': 90, 'required_capability': 'B'},
    ],
}


def _merge(base: dict, over: dict):
    """over 를 base 위에 재귀 병합 (dict 는 깊게, 그 외/리스트는 통째 교체)."""
    for k, v in over.items():
        if isinstance(v, dict) and isinstance(base.get(k), dict):
            _merge(base[k], v)
        else:
            base[k] = v


class ScenarioLoader:
    """scenario_tasks.yaml 로딩. 파일 없으면 내장 기본값."""

    def __init__(self, config_path: str = None):
        self.config_path = config_path or DEFAULT_CONFIG_PATH
        self._cfg = None

    def load(self) -> dict:
        """
        시나리오 설정 dict 반환.

        Returns 키:
            deadline{mode}, cost{alpha,beta,gamma,miss_penalty,eps},
            coalition{enabled,r,min_duration}, rendezvous{gamma}, detection{range},
            capabilities[], robots{max_speed,list[{id,capability_set}]},
            tasks[{id,label,position,base_duration,
                   deadline_mission_start,deadline_from_discovery,required_capability}]
            (+ 하위호환: robot_starts, num_robots, map_file)
        """
        cfg = copy.deepcopy(_DEFAULTS)
        if self.config_path and os.path.exists(self.config_path):
            with open(self.config_path) as f:
                loaded = yaml.safe_load(f) or {}
            _merge(cfg, loaded)
            cfg['_loaded_from'] = self.config_path
        else:
            cfg['_loaded_from'] = None  # 내장 기본값 사용

        # 하위호환 키 (기존 호출부 보호)
        cfg.setdefault('robot_starts', [(0.0, 0.0), (0.5, 0.0), (0.25, 0.4)])
        cfg.setdefault('num_robots', len(cfg['robots']['list']))
        cfg.setdefault('map_file', None)
        self._cfg = cfg
        return cfg

    # --- 편의 접근자 ---
    def tasks(self) -> list:
        return (self._cfg or self.load())['tasks']

    def deadline_mode(self) -> str:
        return (self._cfg or self.load())['deadline']['mode']

    def robot_capabilities(self) -> dict:
        """{robot_id: set(capability)}"""
        robots = (self._cfg or self.load())['robots']['list']
        return {r['id']: set(r['capability_set']) for r in robots}
