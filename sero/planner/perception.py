"""더미를 보는 카메라 모델과 '찾는 택배가 어디 있을까' 추정.

진짜 더미(PileItem)에서 카메라로 알 수 있는 것만 꺼내 준다.
  - 송장이 위를 보고, 송장 자리가 다른 택배에 안 가렸으면 읽힘 (label_read_p 확률로 성공)
  - 위가 다 보이는 택배는 가로·세로(오차 있음)와 상자/비닐 구분을 앎. 높이는 깊이 카메라로 앎
  - 덮인 택배는 무엇인지도, 있는지도 모름

실제 로봇에서는 이 클래스 자리에 검출(분할) + 깊이 + 바코드 인식 결과가 들어간다. 플래너는 구분하지 못한다.
"""
from __future__ import annotations

import math
import random

from sero.core.rules import Search
from sero.data.generator import SIZE_CLASSES

LABEL_HALF = 0.05    # 송장에서 바코드가 있는 부분의 절반 크기 (m)


class PileCamera:
    def __init__(self, pile: dict, cfg: Search, seed: int = 0):
        self.pile, self.cfg = pile, cfg
        rng = random.Random(seed + 3000)
        self.readable: set[str] = set()
        self.occluders: dict[str, set[str]] = {}
        self.seen_size: dict[str, tuple[float, float]] = {}
        self.seen_kind: dict[str, str] = {}
        for pid, it in pile.items():
            d = it.parcel.dims
            hx, hy = d.l / 2000, d.w / 2000
            lx = it.x + rng.uniform(-1, 1) * max(0.0, hx - LABEL_HALF)
            ly = it.y + rng.uniform(-1, 1) * max(0.0, hy - LABEL_HALF)
            if it.label_up and rng.random() < cfg.label_read_p:
                self.readable.add(pid)
            self.occluders[pid] = {
                j for j in it.covered_by
                if abs(pile[j].x - lx) < pile[j].parcel.dims.l / 2000 + LABEL_HALF
                and abs(pile[j].y - ly) < pile[j].parcel.dims.w / 2000 + LABEL_HALF}
            self.seen_size[pid] = (d.l + rng.gauss(0, cfg.size_noise_mm), d.w + rng.gauss(0, cfg.size_noise_mm))
            flip = rng.random() < cfg.kind_error_p
            self.seen_kind[pid] = ("poly" if it.parcel.kind == "box" else "box") if flip else it.parcel.kind

    def labels(self, unknown, in_pile: set[str]) -> list[str]:
        """지금 카메라로 새로 읽히는 송장."""
        return sorted(i for i in unknown if i in self.readable and not (self.occluders[i] & in_pile))

    def likelihood(self, pid: str, p) -> float:
        """위가 다 보이는 택배 pid가 목록의 p일 가능도 (정규화 안 됨)."""
        a, b = self.seen_size[pid]
        k = 1 - self.cfg.kind_error_p if self.seen_kind[pid] == p.kind else self.cfg.kind_error_p
        if not self.cfg.know_kind:
            k = 1.0
        if self.cfg.manifest_size == "dims":     # 터미널에서 잰 실제 크기가 DB에 있을 때
            s = self.cfg.size_noise_mm + 5
            return k * math.exp(-((a - p.dims.l) ** 2 + (b - p.dims.w) ** 2) / (2 * s * s)) / (s * s)
        lo, hi = SIZE_CLASSES[p.size_class][1]   # 크기 등급만 있을 때
        m = 2 * self.cfg.size_noise_mm
        inside = lo - m <= b and a <= hi + m
        return k * (1.0 if inside else 1e-3) / (hi - lo) ** 2

    def p_wanted(self, pid: str, wanted, unlocated) -> float:
        """송장이 안 읽힌 택배 pid가 지금 필요한 택배 중 하나일 확률."""
        tot = sum(self.likelihood(pid, p) for p in unlocated.values())
        return sum(self.likelihood(pid, unlocated[c]) for c in wanted if c in unlocated) / tot if tot > 0 else 0.0

    def hidden_under(self, pid: str) -> float:
        """pid를 치우면 새로 보일 수 있는 공간 부피 (m³): 바닥 넓이 × 아래면 높이."""
        it = self.pile[pid]
        return it.parcel.dims.l * it.parcel.dims.w / 1e6 * it.base
