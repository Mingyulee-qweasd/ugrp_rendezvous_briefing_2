"""
core/vlm_allocator.py

랑데부 시점 VLM(Gemini/Vertex AI) 기반 task allocation. 본 연구의 핵심 기여.
TaskAllocator 와 동일한 출력 스키마를 반환하므로 호출부(task_manager)·로봇측 무수정.

설계:
- VLM 은 "어느 로봇 ↔ 어느 task_id 매칭, explore 여부"만 결정. position·duration 은
  VLM 출력이 아니라 시스템이 보유한 GT(tasks)에서 채운다(좌표 환각 차단).
- 입력 이미지는 merged_map 만(GT 금지) — vlm_image.render_state_image.
- Vertex SDK 는 lazy import — 미설치/인증 실패 시 fallback(heuristic→EXPLORE-all).
- 동기 callable. 네트워크 호출 스레딩은 task_manager(Phase 4)에서.
"""
import os
import json
import math
import time
import base64

SYSTEM_PROMPT = (
    "너는 다중 로봇 탐사 임무의 중앙 임무 할당 지휘관이다. 랑데부(전 로봇이 통신 범위에 "
    "모인 시점)에 아래 정보를 종합해 각 로봇을 '특정 task 수행(TASK)' 또는 '미탐사 영역 "
    "탐사(EXPLORE)' 중 하나에 배정한다.\n"
    "입력: (1) 각 로봇 위치·배터리%, (2) 발견된 task별 위치·마감까지 남은시간·수행시간·필요역량, "
    "(3) 로봇×task 직선거리 행렬, (4) 전체 커버리지%, (5) 남은/완료 task 수, "
    "(6) 점유격자 지도 이미지(로봇=색 원 R라벨, task=주황 사각형 T라벨, RV=자홍 마름모, "
    "흰=탐사됨/회색=미탐사/검정=장애물).\n"
    "판단 기준: 마감 임박 task 우선 처리하되 도달 가능하고 배터리 충분한 로봇 배정 / "
    "배터리 낮은(<20%) 로봇은 가까운 task 또는 탐사로 보수적 배정 / 커버리지가 낮으면 "
    "일부 로봇을 EXPLORE 에 배정 / 시급하거나 넓은 task 엔 여러 로봇을 같은 task 에 배정해도 된다 / "
    "미발견(목록에 없는) task_id 는 절대 생성하지 마라.\n"
    "일부 로봇은 랑데부에 오지 않았을 수 있다(이미 task 를 수행 중일 가능성 — absent_robots 참조). "
    "부재 로봇이 수행 중인 task 가 시급하거나 도움이 필요하면, 모인 로봇을 그 task(같은 task_id)에 "
    "추가로 배정해 도울 수 있다(coalition).\n"
    "지정된 JSON 스키마로만, 각 로봇마다 한 항목씩 답하라."
)

RESPONSE_SCHEMA = {
    "type": "object",
    "properties": {
        "assignments": {
            "type": "array",
            "items": {
                "type": "object",
                "properties": {
                    "robot_id": {"type": "integer"},
                    "action": {"type": "string", "enum": ["TASK", "EXPLORE"]},
                    "task_id": {"type": "integer", "nullable": True},
                    "reason": {"type": "string"},
                },
                "required": ["robot_id", "action"],
            },
        },
    },
    "required": ["assignments"],
}


class VLMAllocator:
    def __init__(self, num_robots=3, project='aprl-general', location='us-central1',
                 key_path='/secrets/gcp_key.json', model='gemini-2.5-flash',
                 temperature=0.1, log_dir=None, fallback=None, log_fn=None):
        self.num_robots = num_robots
        self.project = project
        self.location = location
        self.key_path = key_path
        self.model = model
        self.temperature = temperature
        self.log_dir = log_dir          # 파일 로깅 디렉토리(재현성) — None 이면 파일 미기록
        self.fallback = fallback        # TaskAllocator 인스턴스 (heuristic 폴백)
        self.log_fn = log_fn            # ROS 로거 콜백(예: node.get_logger().info) — VLM 답변 라이브 출력
        self.available = None           # None=미시도, True/False=시도 결과(캐시)
        self._init_error = None
        self._model = None
        self._seq = 0
        self.last_reasons = {}      # 최근 호출의 로봇별 reason (RViz 표시용)
        self.last_fallback = False  # 최근 호출이 fallback 이었는지 (RViz 태그용)
        self._last_stats = {'hallucinated_task_ids': [], 'n_missing': 0}  # 최근 파싱 계측(ablation)

    def configure(self, cfg):
        v = (cfg or {}).get('vlm', {})
        self.model = v.get('model', self.model)
        self.location = v.get('location', self.location)
        self.temperature = v.get('temperature', self.temperature)
        self.key_path = v.get('key_path', self.key_path)

    def _ensure_vertex(self):
        if self.available is not None:
            return self.available
        try:
            import vertexai
            from vertexai.generative_models import GenerativeModel, Part, GenerationConfig
            from google.oauth2 import service_account
            creds = service_account.Credentials.from_service_account_file(
                self.key_path, scopes=['https://www.googleapis.com/auth/cloud-platform'])
            vertexai.init(project=self.project, location=self.location, credentials=creds)
            self._Part = Part
            self._GenerationConfig = GenerationConfig
            self._model = GenerativeModel(self.model)
            self.available = True
        except Exception as exc:
            self._init_error = f'{type(exc).__name__}: {exc}'
            self.available = False
        return self.available

    def allocate(self, robots, tasks, explore_value=None, now=0.0, *,
                 battery=None, coverage=None, image_b64=None,
                 dist_matrix=None, counts=None, absent_robots=None):
        self._seq += 1
        seq = self._seq
        explore_value = explore_value or {}
        battery = battery or {}
        if not self._ensure_vertex():
            return self._fallback(robots, tasks, explore_value, now, seq, 'init', self._init_error)

        state = self._build_state(robots, tasks, explore_value, now,
                                  battery, coverage, dist_matrix, counts, absent_robots)
        prompt = SYSTEM_PROMPT + "\n\n## STATE\n" + json.dumps(state, ensure_ascii=False)
        parts = [self._Part.from_text(prompt)]
        if image_b64:
            parts.append(self._Part.from_data(base64.b64decode(image_b64), mime_type='image/png'))

        t0 = time.perf_counter()
        try:
            resp = self._model.generate_content(
                parts,
                generation_config=self._GenerationConfig(
                    temperature=self.temperature,
                    response_mime_type='application/json',
                    response_schema=RESPONSE_SCHEMA))
            raw = resp.text
        except Exception as exc:
            return self._fallback(robots, tasks, explore_value, now, seq, 'api',
                                  f'{type(exc).__name__}: {exc}', state=state,
                                  prompt=prompt, image_b64=image_b64)
        latency_ms = round((time.perf_counter() - t0) * 1000, 1)

        try:
            parsed = json.loads(raw)
        except Exception as exc:
            return self._fallback(robots, tasks, explore_value, now, seq, 'parse',
                                  f'{type(exc).__name__}: {exc}', state=state,
                                  prompt=prompt, image_b64=image_b64, raw=raw)

        assign = self._to_assignment(parsed, robots, tasks)
        if assign is None:
            return self._fallback(robots, tasks, explore_value, now, seq, 'validate',
                                  'parsed 에 assignments 없음', state=state, prompt=prompt,
                                  image_b64=image_b64, raw=raw, parsed=parsed)

        self._log(seq, state, prompt, image_b64, raw, parsed, assign,
                  {'model': self.model, 'temperature': self.temperature,
                   'latency_ms': latency_ms, 'fallback_used': False,
                   'tier': None, 'error': None, **self._last_stats})
        self._emit(self._summarize(seq, latency_ms, parsed, assign))   # ROS 로그에 VLM 답변
        self.last_reasons = {a.get('robot_id'): (a.get('reason') or '')
                             for a in parsed.get('assignments', []) if isinstance(a, dict)}
        self.last_fallback = False
        return assign

    def _build_state(self, robots, tasks, explore_value, now,
                     battery, coverage, dist_matrix, counts, absent_robots=None):
        rids = sorted(robots)
        if dist_matrix is None:
            dist_matrix = {r: {t['id']: round(math.hypot(robots[r][0] - t['position'][0],
                                                          robots[r][1] - t['position'][1]), 2)
                               for t in tasks} for r in rids}
        return {
            'sim_time': round(now, 1),
            'coverage_pct': round(coverage, 1) if coverage is not None else None,
            'tasks_remaining': (counts or {}).get('remaining', len(tasks)),
            'tasks_done': (counts or {}).get('done', 0),
            'robots': [{'robot_id': r,
                        'position': [round(robots[r][0], 2), round(robots[r][1], 2)],
                        'battery_pct': round(battery.get(r, 100.0), 1),
                        'explore_value': explore_value.get(r, 0)} for r in rids],
            'absent_robots': absent_robots or [],   # 안 온 로봇(주로 task 수행 중) — 도움 배정 컨텍스트
            'tasks': [{'task_id': t['id'], 'label': t.get('label'),
                       'position': [round(t['position'][0], 2), round(t['position'][1], 2)],
                       'time_to_deadline': round(t['deadline'] - now, 1),
                       'duration': t['base_duration'],
                       'required_capability': t.get('required_capability'),
                       'in_progress_by': t.get('in_progress_by', [])} for t in tasks],
            'distance_matrix': dist_matrix,
        }

    def _to_assignment(self, parsed, robots, tasks):
        """VLM 출력 → {rid: {task_id,position,duration}|'EXPLORE'}. 환각 차단·GT 좌표."""
        if not isinstance(parsed, dict) or 'assignments' not in parsed:
            return None
        tmap = {t['id']: t for t in tasks}
        out = {}
        hallucinated = []
        for item in parsed.get('assignments', []):
            if not isinstance(item, dict):
                continue
            rid = item.get('robot_id')
            if rid not in robots:
                continue
            tid = item.get('task_id')
            if item.get('action') != 'EXPLORE' and tid is not None and tid not in tmap:
                hallucinated.append(tid)   # 존재하지 않는 task_id 생성(환각) — 계측
            if item.get('action') == 'EXPLORE' or tid is None or tid not in tmap:
                out[rid] = 'EXPLORE'
            else:
                t = tmap[tid]
                out[rid] = {'task_id': tid,
                            'position': [float(t['position'][0]), float(t['position'][1])],
                            'duration': float(t['base_duration'])}
        n_missing = sum(1 for r in robots if r not in out)   # 응답 누락(setdefault 전)
        for r in robots:
            out.setdefault(r, 'EXPLORE')   # 응답 누락 로봇 → 탐사(정지 방지)
        self._last_stats = {'hallucinated_task_ids': hallucinated, 'n_missing': n_missing}
        return out

    def _fallback(self, robots, tasks, explore_value, now, seq, tier, error,
                  state=None, prompt=None, image_b64=None, raw=None, parsed=None):
        if self.fallback is not None:
            assign = self.fallback.allocate(robots, tasks, explore_value, now)
            used = 'heuristic'
        else:
            assign = {r: 'EXPLORE' for r in robots}
            used = 'explore'
        self._log(seq, state, prompt, image_b64, raw, parsed, assign,
                  {'model': self.model, 'temperature': self.temperature,
                   'latency_ms': None, 'fallback_used': True,
                   'tier': f'{tier}->{used}', 'error': error})
        self._emit(f'[VLM] seq={seq} FALLBACK {tier}->{used} : {error}')
        self.last_reasons = {}
        self.last_fallback = True
        return assign

    def _emit(self, msg):
        """ROS 로거 콜백으로 한 줄 출력(있을 때만). 실패가 할당을 막지 않게."""
        if self.log_fn:
            try:
                self.log_fn(msg)
            except Exception:
                pass

    def _summarize(self, seq, latency_ms, parsed, assign):
        """VLM 답변 한 줄 요약: 로봇별 결정 + 이유."""
        reasons = {a.get('robot_id'): (a.get('reason') or '')
                   for a in (parsed.get('assignments', []) if isinstance(parsed, dict) else [])}
        parts = []
        for r in sorted(assign):
            v = assign[r]
            tgt = 'EXPLORE' if not isinstance(v, dict) else f"T{v['task_id']}"
            rsn = reasons.get(r, '')[:50]
            parts.append(f'R{r}→{tgt}' + (f'({rsn})' if rsn else ''))
        return f'[VLM] seq={seq} {latency_ms}ms | ' + '  '.join(parts)

    def _log(self, seq, state, prompt, image_b64, raw, parsed, assign, meta):
        if not self.log_dir:
            return
        try:
            sub = f'seq_{seq:03d}_{round((state or {}).get("sim_time", 0))}'
            d = os.path.join(self.log_dir, sub)
            os.makedirs(d, exist_ok=True)
            if prompt:
                open(os.path.join(d, 'prompt.txt'), 'w').write(prompt)
            if state is not None:
                json.dump(state, open(os.path.join(d, 'state.json'), 'w'),
                          ensure_ascii=False, indent=2)
            if image_b64:
                open(os.path.join(d, 'image.png'), 'wb').write(base64.b64decode(image_b64))
            if raw is not None:
                open(os.path.join(d, 'response_raw.txt'), 'w').write(raw)
            if parsed is not None:
                json.dump(parsed, open(os.path.join(d, 'parsed.json'), 'w'),
                          ensure_ascii=False, indent=2)
            json.dump({str(k): v for k, v in assign.items()},
                      open(os.path.join(d, 'assignment.json'), 'w'),
                      ensure_ascii=False, indent=2)
            json.dump(meta, open(os.path.join(d, 'meta.json'), 'w'),
                      ensure_ascii=False, indent=2)
        except Exception:
            pass   # 로깅 실패가 할당을 막지 않게
