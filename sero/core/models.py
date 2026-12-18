"""도메인 모델: 모든 모듈이 공유하는 데이터 형식.

좌표계 (트럭 짐칸 기준, 단위 mm)
    x: 앞벽(가장 안쪽) = 0  →  뒷문 = L
    y: 왼쪽 벽 = 0  →  오른쪽 벽(옆문 쪽) = W
    z: 바닥 = 0  →  위
"""
from __future__ import annotations

from dataclasses import dataclass, field
from functools import cached_property
from pathlib import Path
from typing import Literal

import yaml

ZONES = ("A", "B", "C", "D")  # A = 처음 배송 = 문 쪽 … D = 나중 배송 = 맨 안쪽
Kind = Literal["box", "poly"]
Door = Literal["rear", "side"]


@dataclass(frozen=True)
class Dims:
    l: int  # 바닥 긴 변
    w: int  # 바닥 짧은 변
    h: int  # 높이 (위아래는 뒤집지 않음)

    @property
    def volume_l(self) -> float:
        return self.l * self.w * self.h / 1e6


@dataclass(frozen=True)
class Stop:
    """루트 위 정류지. 코드 형식: 101A01 = 라우트 101 · 권역 A · 순번 01."""

    code: str
    route: str
    zone: str
    seq: int        # 루트 전체 배송 순서 (1 = 첫 배송)
    building: str   # 같은 건물이면 순서 자유
    address: str


@dataclass(frozen=True)
class Route:
    id: str
    stops: tuple[Stop, ...]

    def stop(self, code: str) -> Stop:
        return self._index[code]

    @cached_property
    def _index(self) -> dict[str, Stop]:
        return {s.code: s for s in self.stops}


@dataclass(frozen=True)
class Parcel:
    id: str
    barcode: str
    stop_code: str | None   # None = 루트 목록에 없는 택배 (다른 루트가 섞임)
    dims: Dims              # 실제 크기 — 로봇은 집어 든 순간에 안다
    weight_kg: float
    kind: Kind
    fragile: bool
    size_class: str         # 송장 데이터의 크기 등급 (극소/소/중/대)


@dataclass(frozen=True)
class TruckSpec:
    name: str
    L: int
    W: int
    H: int
    max_stack_height: int
    door_clearance: int
    max_payload_kg: float
    side_x0: int
    side_x1: int
    side_depth: int

    @property
    def side_y0(self) -> int:
        return self.W - self.side_depth

    @classmethod
    def load(cls, path: str | Path) -> "TruckSpec":
        d = yaml.safe_load(Path(path).read_text(encoding="utf-8"))
        L, W, H = d["inner_mm"]
        sd = d["side_door"]
        return cls(
            name=d["name"], L=L, W=W, H=H,
            max_stack_height=min(d.get("max_stack_height_mm", H), H),
            door_clearance=d.get("door_clearance_mm", 0),
            max_payload_kg=d.get("max_payload_kg", 1e9),
            side_x0=sd["zone_x_mm"][0], side_x1=sd["zone_x_mm"][1], side_depth=sd["zone_depth_mm"],
        )


@dataclass
class Placement:
    parcel_id: str
    x: int
    y: int
    z: int
    dx: int
    dy: int
    dz: int
    door: Door
    load_index: int          # 몇 번째로 실었나
    rank: int                # 배송 그룹 순번 (작을수록 먼저 배송)
    zone: str
    stop_code: str

    @property
    def x1(self) -> int:
        return self.x + self.dx

    @property
    def y1(self) -> int:
        return self.y + self.dy

    @property
    def z1(self) -> int:
        return self.z + self.dz


@dataclass
class ExceptionEvent:
    """예외 알림: [무슨 일 / 어디 / 해 줄 일] (docs/architecture.md 2-7)."""

    level: Literal["urgent", "request", "info"]
    kind: str
    what: str
    where: str
    action: str
    parcel_ids: list[str] = field(default_factory=list)

    def message(self) -> str:
        return f"[{self.what}] {self.where} → {self.action}"
