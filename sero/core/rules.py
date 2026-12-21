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
class Access:
    """로봇이 문 쪽에서 택배를 넣을 수 있는 조건 (rules/robots/<robot>.yaml)."""
    lane_clear: bool = False             # 넣는 길(택배 폭)에 더 높은 택배가 없어야 함
    sweep_clear: bool = False            # 통로 ↔ 놓을 자리 사이(수레보다 문 쪽)에 더 높은 택배가 없어야 함
    corridor_mm: list | None = None      # 붐·수레가 지나가는 바닥 통로 [y0, y1]
    max_base_mm: int | None = None       # 택배 밑면을 놓을 수 있는 최대 높이 (단일 팔: 팔이 천장 아래로 들어감)
    max_overreach_mm: int = 600          # 통로에 놓인 택배 너머로 내밀 수 있는 길이


@dataclass
class Search:
    """더미에서 찾는 방법 (sero/planner/perception.py)."""
    policy: str = "belief"          # oracle / blind / camera / belief
    manifest_size: str = "class"    # DB에 있는 크기 정보: class(등급) / dims(실측)
    know_kind: bool = True          # DB에 상자/비닐 구분이 있나
    label_read_p: float = 0.95
    size_noise_mm: float = 15
    kind_error_p: float = 0.03


@dataclass
class Capacity:
    expected_fill: float = 0.5   # 짐칸 부피 대비 실제로 실리는 비율 (시뮬레이션 기준선)


@dataclass
class Lookahead:
    k: int = 6            # 점수 상위 몇 개를 미리 놓아 볼지 (1 = 끔)
    band_mm: int = 600    # 이 깊이 안의 자리끼리는 같은 벽으로 보고 빈틈으로 비교
    lag_mm: int = 30      # 창 안에서 순번이 1 뒤일 때마다 빈틈 mm로 환산한 벌점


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
    search: Search = field(default_factory=Search)
    access: Access = field(default_factory=Access)
    robot: str = "crane"          # rules/robots/<robot>.yaml — 도달 높이·동작 시간

    @classmethod
    def load(cls, path: str | Path = DEFAULT_RULES, **overrides) -> "LoadingRules":
        d = yaml.safe_load(Path(path).read_text(encoding="utf-8")) or {}
        d.update(overrides)
        # 도달 높이는 로봇 모델 파일에서 가져온다 (직접 덮어쓴 값이 있으면 그것 우선)
        robot_file = ROOT / "rules" / "robots" / f"{d.get('robot', 'crane')}.yaml"
        if robot_file.exists():
            rd = yaml.safe_load(robot_file.read_text(encoding="utf-8"))
            d.setdefault("access", rd.get("access") or {})
            if rd.get("use_side_door") is False and "side_zone" not in overrides:
                d["side_zone"] = {**(d.get("side_zone") or {}), "enabled": False}
            reach = dict(d.get("robot_reach") or {})
            if "height_by_depth_mm" not in (overrides.get("robot_reach") or {}):
                reach["height_by_depth_mm"] = rd["reach_height_by_depth_mm"]
            d["robot_reach"] = reach
        nested = {"side_zone": SideZoneRules, "score": ScoreWeights, "lookahead": Lookahead, "capacity": Capacity, "robot_reach": RobotReach, "access": Access, "search": Search}
        kw = {k: (nested[k](**v) if k in nested else v) for k, v in d.items()}
        return cls(**kw)
