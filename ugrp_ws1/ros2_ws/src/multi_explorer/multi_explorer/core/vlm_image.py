"""
core/vlm_image.py

merged_map(OccupancyGrid 데이터) + 로봇·task·랑데부 오버레이 → PNG/base64.
VLM(Gemini) 멀티모달 입력 이미지용. 순수 Python — ROS·matplotlib 의존 없음.

불변식: 입력은 merged_map(관측 union)만 — world_map(GT) 절대 금지.
좌표: occupancy row 0 = origin_y(하단). 표시용 np.flipud 후 모든 마커를
py=(H-1-row) 동일 변환에 통과시켜 맵-마커 정렬을 보장한다.
"""
import io
import base64
import numpy as np
from PIL import Image, ImageDraw

# robot_agent_node.py:64 ROBOT_COLORS(0~1)를 0~255로 미러 — 그 모듈(rclpy 무거움) import 회피용 로컬 복사.
ROBOT_COLORS = [(229, 25, 25), (25, 204, 51), (51, 102, 255), (153, 51, 204)]  # tb3_0 빨강 / 1 초록 / 2 파랑 / 3 보라
TASK_COLOR = (255, 140, 0)   # 주황
RV_COLOR = (255, 0, 255)     # 자홍
TEXT_COLOR = (0, 0, 0)


def _map_to_rgb(map_data):
    """OccupancyGrid int8 → RGB uint8. map_visualizer.MapRenderer._map_to_rgb 와 동일 규칙(인라인 — import 회피)."""
    h, w = map_data.shape
    rgb = np.full((h, w, 3), 128, dtype=np.uint8)         # -1 unknown = 회색
    rgb[(map_data >= 0) & (map_data <= 50)] = (255, 255, 255)  # free = 흰
    rgb[map_data > 50] = (0, 0, 0)                         # occupied = 검정
    return rgb


def render_state_image(merged_data, info, robots, tasks,
                       rv_point=None, coverage=None, upscale=4):
    """
    Args:
        merged_data: np.ndarray (h,w) int8  [merged_map 만 — GT 금지]
        info: {'resolution','origin_x','origin_y','height','width'}
        robots: {rid: (x, y, battery)}
        tasks:  [{'id','position':(x,y), ...}]  (발견된 것만)
        rv_point: [x,y] | None
        coverage: float(%) | None
    Returns:
        (png_bytes, base64_str)
    """
    res = info['resolution']
    ox, oy = info['origin_x'], info['origin_y']
    H, W = merged_data.shape

    img = Image.fromarray(np.flipud(_map_to_rgb(merged_data))).convert('RGB')
    img = img.resize((W * upscale, H * upscale), Image.NEAREST)
    draw = ImageDraw.Draw(img)

    def w2p(wx, wy):
        col = (wx - ox) / res
        row = (wy - oy) / res
        return int(col * upscale), int((H - 1 - row) * upscale)

    r = max(3, upscale + 2)

    for rid, (rx, ry, batt) in sorted(robots.items()):
        px, py = w2p(rx, ry)
        col = ROBOT_COLORS[rid % len(ROBOT_COLORS)]
        draw.ellipse([px - r, py - r, px + r, py + r], fill=col, outline=(0, 0, 0))
        draw.text((px + r + 1, py - r), f'R{rid} {batt:.0f}%', fill=col)

    for t in tasks:
        px, py = w2p(t['position'][0], t['position'][1])
        draw.rectangle([px - r, py - r, px + r, py + r], outline=TASK_COLOR, width=2)
        draw.text((px + r + 1, py + 1), f"T{t['id']}", fill=TASK_COLOR)

    if rv_point is not None:
        px, py = w2p(rv_point[0], rv_point[1])
        s = r + 2
        draw.polygon([(px, py - s), (px + s, py), (px, py + s), (px - s, py)],
                     outline=RV_COLOR)
        draw.text((px + s + 1, py - s), 'RV', fill=RV_COLOR)

    if coverage is not None:
        draw.text((4, 4), f'coverage {coverage:.0f}%', fill=TEXT_COLOR)

    buf = io.BytesIO()
    img.save(buf, format='PNG')
    raw = buf.getvalue()
    return raw, base64.b64encode(raw).decode()
