"""적재 규칙 설정 (rules/loading.yaml)."""
from __future__ import annotations

from dataclasses import dataclass, field
from pathlib import Path

import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[2]
DEFAULT_RULES = ROOT / "rules" / "loading.yaml"
DEFAULT_TRUCK = ROOT / "rules" / "trucks" / "1t_box_rear_side.yaml"


@dataclass
class SideZoneRules:
    enabled: bool = True
    small_max_dim_mm: int = 300
    small_max_volume_l: float = 10
    fill_factor: float = 0.6


@dataclass
class ScoreWeights:
    group_lag: float = 1.0
    distance: float = 0.5
    from_buffer: float = 0.3
    size: float = 0.02


@dataclass
class RobotReach:
    """로봇 팔이 놓을 수 있는 최대 높이 (깊이 x별). 뒷문 밖에서 팔을 뻗으므로 안쪽일수록 낮다.
    가정값 — 로봇 URDF(팔 길이·관절 범위)가 정해지면 계산값으로 바꾼다."""
    enabled: bool = True
    height_by_depth_mm: list = field(default_factory=lambda: [[0, 1200], [1000, 1300], [2000, 1450], [2850, 1550]])

    def limit(self, x_mm):
        """깊이 x(mm, 앞벽=0)에서 놓을 수 있는 최대 높이. numpy 배열도 받음."""
        xs, hs = zip(*self.height_by_depth_mm)
        return np.interp(x_mm, xs, hs)


@dataclass
class Capacity:
    expected_fill: float = 0.5   # 짐칸 부피 대비 실제로 실리는 비율 (시뮬레이션 기준선)


@dataclass
class Lookahead:
    k: int = 6            # 점수 상위 몇 개를 미리 놓아 볼지 (1 = 끔)
    band_mm: int = 600    # 이 깊이 안의 자리끼리는 같은 벽으로 보고 빈틈으로 비교
    lag_mm: int = 30      # 창 안에서 순번이 1 뒤일 때마다 빈틈 mm로 환산한 벌점


@dataclass
class Timing:
    pick_place: float = 14
    relocate: float = 9
    read_label: float = 5
    side_reposition: float = 40


@dataclass
class LoadingRules:
    window_size: int = 5
    max_blocking: int = 2
    group_same_building: bool = True
    min_support_ratio: float = 0.7
    min_support_ratio_poly: float = 0.5
    heavy_on_light_factor: float = 3.0
    heavy_on_light_margin_kg: float = 1.0
    poly_support_max_kg: float = 3.0
    poly_prefer_top: bool = True
    fragile_no_load: bool = True
    allow_rotation: bool = True
    grid_mm: int = 10
    seed_step_mm: int = 100
    search_step_mm: int = 50
    side_zone: SideZoneRules = field(default_factory=SideZoneRules)
    score: ScoreWeights = field(default_factory=ScoreWeights)
    lookahead: Lookahead = field(default_factory=Lookahead)
    capacity: Capacity = field(default_factory=Capacity)
    robot_reach: RobotReach = field(default_factory=RobotReach)
    timing_s: Timing = field(default_factory=Timing)

    @classmethod
    def load(cls, path: str | Path = DEFAULT_RULES, **overrides) -> "LoadingRules":
        d = yaml.safe_load(Path(path).read_text(encoding="utf-8")) or {}
        d.update(overrides)
        nested = {"side_zone": SideZoneRules, "score": ScoreWeights, "timing_s": Timing, "lookahead": Lookahead, "capacity": Capacity, "robot_reach": RobotReach}
        kw = {k: (nested[k](**v) if k in nested else v) for k, v in d.items()}
        return cls(**kw)
