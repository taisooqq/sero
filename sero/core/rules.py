"""적재 규칙 설정 (rules/loading.yaml)."""
from __future__ import annotations

from dataclasses import dataclass, field
from pathlib import Path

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
    timing_s: Timing = field(default_factory=Timing)

    @classmethod
    def load(cls, path: str | Path = DEFAULT_RULES, **overrides) -> "LoadingRules":
        d = yaml.safe_load(Path(path).read_text(encoding="utf-8")) or {}
        d.update(overrides)
        nested = {"side_zone": SideZoneRules, "score": ScoreWeights, "timing_s": Timing}
        kw = {k: (nested[k](**v) if k in nested else v) for k, v in d.items()}
        return cls(**kw)
