#!/usr/bin/env python3
"""maps/make_simple_map.py — 단순 개방맵 생성기 (STUCK 저감용).

넓은 개방 직사각형 + 테두리 벽 + 성긴 비대칭 기둥(원기둥·사각기둥).
virtual_simulator._load_map 가 읽는 ROS map_server PGM+YAML 산출.
간격 ≥2.5m (로봇 ~0.21m + inflation 0.15m 대비 충분) → 끼임 트리거 제거.

실행: python3 maps/make_simple_map.py   (numpy + PIL 필요 — ROS 컨테이너에 있음)
"""
import os
import numpy as np
from PIL import Image

HERE = os.path.dirname(os.path.abspath(__file__))
RES = 0.05
W_M, H_M = 22.0, 16.0                 # world 폭·높이 (m)
ORIGIN = [-11.0, -8.0, 0.0]           # 좌하단 world 좌표 → world (0,0)=중심
W = int(round(W_M / RES))             # 440
H = int(round(H_M / RES))             # 320
BORDER_M = 0.25                       # 테두리 벽 두께
SPAWN = (0.0, 0.4)                    # ROBOT_STARTS 중심 (비워둘 영역)

# 기둥: (kind, cx, cy, size)  — kind 'cyl'(반지름 m) | 'sq'(한 변 m). 성긴 비대칭 산포.
PILLARS = [
    ('cyl', -6.5,  4.5, 0.45),
    ('cyl',  1.5,  3.5, 0.45),
    ('cyl',  5.0, -4.0, 0.45),
    ('sq',   7.0,  5.0, 0.70),
    ('sq',  -7.5, -1.5, 0.70),
    ('sq',  -3.5, -5.5, 0.60),
]


def w2g(wx, wy):
    """world → grid (row, col). row0 = world y 최소 (world 방향)."""
    return int(round((wy - ORIGIN[1]) / RES)), int(round((wx - ORIGIN[0]) / RES))


def main():
    grid = np.full((H, W), 255, dtype=np.uint8)          # 255=free, 0=wall/obstacle
    b = int(round(BORDER_M / RES))
    grid[:b, :] = 0; grid[-b:, :] = 0; grid[:, :b] = 0; grid[:, -b:] = 0
    rr, cc = np.ogrid[:H, :W]
    for kind, cx, cy, size in PILLARS:
        rc, ccol = w2g(cx, cy)
        if kind == 'cyl':
            rpx = int(round(size / RES))
            grid[(rr - rc) ** 2 + (cc - ccol) ** 2 <= rpx ** 2] = 0
        else:
            h = int(round((size / 2) / RES))
            grid[max(0, rc - h):rc + h + 1, max(0, ccol - h):ccol + h + 1] = 0

    # map_server 규약: 저장 PGM row0=top(=world y max). world 방향 배열을 flipud 후 저장
    # → 로더가 다시 flipud 하면 원래 world 배열 복원.
    Image.fromarray(np.flipud(grid), mode='L').save(os.path.join(HERE, 'simple_open.pgm'))
    with open(os.path.join(HERE, 'simple_open.yaml'), 'w') as f:
        f.write(f"image: simple_open.pgm\nmode: trinary\nresolution: {RES}\n"
                f"origin: [{ORIGIN[0]}, {ORIGIN[1]}, {ORIGIN[2]}]\nnegate: 0\n"
                f"occupied_thresh: 0.65\nfree_thresh: 0.25\n")

    # ── 자체검증 ──
    print(f"saved simple_open.pgm  shape=(H{H},W{W})  world={W_M}x{H_M}m  "
          f"free={(grid == 255).mean() * 100:.1f}%")
    pts = [(cx, cy) for _, cx, cy, _ in PILLARS] + [SPAWN]
    mind = min(np.hypot(pts[i][0] - pts[j][0], pts[i][1] - pts[j][1])
               for i in range(len(pts)) for j in range(i + 1, len(pts)))
    print(f"min pairwise dist (기둥+스폰) = {mind:.2f}m   (목표 ≥2.5m)")
    sr, sc = w2g(*SPAWN)
    print(f"spawn(0,0.4) grid=({sr},{sc}) free={bool(grid[sr, sc] == 255)}")
    ds = grid[::16, ::22]
    print("preview (위=y최대, #=벽/장애물 .=free):")
    for row in np.flipud(ds):
        print('  ' + ''.join('#' if v == 0 else '.' for v in row))


if __name__ == '__main__':
    main()
