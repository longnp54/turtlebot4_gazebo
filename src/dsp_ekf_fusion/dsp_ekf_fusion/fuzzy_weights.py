"""Bộ điều khiển mờ Mamdani cho trọng số DWA (alpha, beta, gamma).

Đầu vào (đã chuẩn hoá về [0, 1]):
    d_goal_norm = khoảng cách tới sub-goal / 10 m
    d_obs_norm  = khoảng cách tới vật cản gần nhất / (v_max * T)
Mỗi đầu vào có 3 tập mờ tam giác: Near, Medium, Far.

Luật 3x3 (GoalDist x ObstacleDist) -> (alpha, beta, gamma), theo bảng trong báo cáo.

Suy diễn Mamdani:
  - độ kích hoạt luật = min(mu_goal, mu_obs)
  - hệ quả của mỗi trọng số là tập mờ tam giác tâm tại giá trị trong bảng
    (nửa độ rộng OUT_HALF_WIDTH); cắt (min) theo độ kích hoạt
  - gộp các luật bằng max
  - giải mờ bằng trọng tâm (centroid) trên miền [0, 1]
"""

from __future__ import annotations

import numpy as np

LEVELS = ('Near', 'Medium', 'Far')

# RULES[goal_level][obs_level] = (alpha, beta, gamma)
RULES = {
    'Near':   {'Near': (0.2, 0.6, 0.2), 'Medium': (0.3, 0.5, 0.2), 'Far': (0.4, 0.3, 0.3)},
    'Medium': {'Near': (0.2, 0.6, 0.2), 'Medium': (0.3, 0.4, 0.3), 'Far': (0.4, 0.2, 0.4)},
    'Far':    {'Near': (0.2, 0.6, 0.2), 'Medium': (0.3, 0.4, 0.3), 'Far': (0.4, 0.2, 0.4)},
}

OUT_HALF_WIDTH = 0.1
_UNIVERSE = np.linspace(0.0, 1.0, 401)


def _tri(x: float, a: float, b: float, c: float) -> float:
    """Hàm thành viên tam giác (a, b, c); a == b hoặc b == c cho dạng vai (shoulder)."""
    if x <= a:
        return 1.0 if a == b else 0.0
    if x >= c:
        return 1.0 if b == c else 0.0
    if x <= b:
        return (x - a) / (b - a) if b > a else 1.0
    return (c - x) / (c - b) if c > b else 1.0


def fuzzify(x: float) -> dict[str, float]:
    x = min(max(float(x), 0.0), 1.0)
    return {
        'Near': _tri(x, 0.0, 0.0, 0.5),
        'Medium': _tri(x, 0.0, 0.5, 1.0),
        'Far': _tri(x, 0.5, 1.0, 1.0),
    }


def _out_set(center: float) -> np.ndarray:
    u = _UNIVERSE
    return np.clip(1.0 - np.abs(u - center) / OUT_HALF_WIDTH, 0.0, 1.0)


# Tập mờ đầu ra dựng sẵn cho từng giá trị xuất hiện trong bảng luật
_OUT_SETS = {v: _out_set(v) for row in RULES.values() for t in row.values() for v in t}


def infer(d_goal_norm: float, d_obs_norm: float) -> tuple[float, float, float]:
    """Trả về (alpha, beta, gamma) đã giải mờ bằng centroid."""
    mu_g = fuzzify(d_goal_norm)
    mu_o = fuzzify(d_obs_norm)
    agg = [np.zeros_like(_UNIVERSE) for _ in range(3)]
    for g in LEVELS:
        for o in LEVELS:
            w = min(mu_g[g], mu_o[o])
            if w <= 0.0:
                continue
            for k, center in enumerate(RULES[g][o]):
                np.maximum(agg[k], np.minimum(w, _OUT_SETS[center]), out=agg[k])
    out = []
    for k in range(3):
        area = float(agg[k].sum())
        out.append(float((agg[k] * _UNIVERSE).sum() / area) if area > 0.0 else RULES['Medium']['Medium'][k])
    return out[0], out[1], out[2]
