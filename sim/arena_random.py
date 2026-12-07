"""layout.yaml의 벽을 피해 로봇과 물체를 무작위로 놓을 자리를 뽑는다(Isaac 없이도 돈다)."""
import math
from pathlib import Path

import numpy as np
import yaml


def wall_segments(layout_path):
    L = yaml.safe_load(Path(layout_path).read_text())
    walls = L['walls']['outer'] + L['walls']['inner']
    return [(np.array(a, float), np.array(b, float)) for a, b in walls], L


def wall_distance(p, segs):
    d = math.inf
    for a, b in segs:
        v = b - a
        t = np.clip((p - a) @ v / (v @ v), 0, 1)
        d = min(d, float(np.linalg.norm(p - (a + t * v))))
    return d


def sample_poses(layout_path, n_objects, robot_radius=0.22, object_radius=0.03, wall_margin=0.03,
                 gap=0.04, seed=None, tries=20000, reserved=()):
    """(로봇 x, y, yaw), [(물체 x, y, yaw), ...]를 돌려준다. 모두 울타리 안, 벽·서로와 겹치지 않음."""
    segs, L = wall_segments(layout_path)
    outer = np.array([p for s in L['walls']['outer'] for p in s], float)
    lo, hi = outer.min(0), outer.max(0)
    rng = np.random.default_rng(seed)
    placed = [(np.array(xy, float), radius) for xy, radius in reserved]  # 고정 소품도 피한다

    def draw(radius):
        for _ in range(tries):
            p = rng.uniform(lo + radius, hi - radius)
            if wall_distance(p, segs) < radius + wall_margin:
                continue
            if any(np.linalg.norm(p - q) < radius + r + gap for q, r in placed):
                continue
            placed.append((p, radius))
            return (float(p[0]), float(p[1]), float(rng.uniform(-180, 180)))
        raise RuntimeError('빈자리를 못 찾음: 물체 수를 줄이세요')

    robot = draw(robot_radius)
    return robot, [draw(object_radius) for _ in range(n_objects)]


if __name__ == '__main__':
    import sys
    print(sample_poses(sys.argv[1], 5, seed=0))
