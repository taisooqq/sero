"""합성 데이터: 루트(정류지 코드), 택배 목록, 뒷문 앞 택배 더미.

실제 주소·지도 연결은 나중 단계. 지금은 "정해진 루트가 입력으로 들어온다"는 전제만 재현한다.
"""
from __future__ import annotations

import random
from dataclasses import dataclass, field

from sero.core.models import ZONES, Dims, Parcel, Route, Stop

# 크기 등급: (비율, 변 길이 범위 mm, 무게 범위 kg)
SIZE_CLASSES = {
    "극소": (0.25, (100, 220), (0.2, 1.5)),
    "소": (0.35, (200, 320), (0.5, 4.0)),
    "중": (0.28, (300, 450), (2.0, 10.0)),
    "대": (0.12, (420, 600), (5.0, 20.0)),
}

# 규격 상자 (우체국 택배상자 1~6호 근사값, mm — 실제 규격은 확인 필요). 크기 등급별로 고른다.
STANDARD_BOXES = {
    "극소": [(220, 190, 90)],
    "소": [(270, 180, 150), (340, 250, 210)],
    "중": [(340, 250, 210), (410, 310, 280)],
    "대": [(480, 380, 340), (520, 480, 400)],
}


def generate_route(n_stops: int = 40, route_no: str = "101", seed: int = 0, same_building_p: float = 0.3) -> Route:
    """권역 A~D에 정류지를 고르게 나누고, 연속된 정류지 일부는 같은 건물로 묶는다."""
    rng = random.Random(seed)
    per_zone = [n_stops // 4 + (1 if i < n_stops % 4 else 0) for i in range(4)]
    stops: list[Stop] = []
    seq, bno = 0, 0
    for zi, zone in enumerate(ZONES):
        for k in range(per_zone[zi]):
            seq += 1
            if k == 0 or rng.random() >= same_building_p:
                bno += 1
                unit = 0
            unit += 1
            building = f"B{bno:03d}"
            stops.append(Stop(
                code=f"{route_no}{zone}{k + 1:02d}", route=route_no, zone=zone, seq=seq,
                building=building, address=f"가상동 {bno}번지 {unit}호",
            ))
    return Route(id=route_no, stops=tuple(stops))


def _sample_class(rng: random.Random) -> str:
    r, acc = rng.random(), 0.0
    for name, (p, _, _) in SIZE_CLASSES.items():
        acc += p
        if r <= acc:
            return name
    return "중"


def generate_parcels(route: Route, seed: int = 0, per_stop: tuple[int, int] = (1, 6),
                     poly_ratio: float = 0.3, fragile_ratio: float = 0.05, n_foreign: int = 0,
                     standard_ratio: float = 0.0) -> list[Parcel]:
    """루트 택배 목록. n_foreign = 목록에 없는 다른 루트 택배 수 (예외 시험용).
    standard_ratio = 상자 중 규격 상자(1~6호) 비율. 나머지는 등급 범위 안에서 무작위 크기."""
    rng = random.Random(seed + 1000)
    parcels: list[Parcel] = []

    def make(pid: str, stop_code: str | None) -> Parcel:
        cls = _sample_class(rng)
        _, (lo, hi), (wlo, whi) = SIZE_CLASSES[cls]
        poly = rng.random() < poly_ratio
        a, b = rng.randint(lo, hi), rng.randint(lo, hi)
        if poly:
            h = rng.randint(50, 120)
            weight = round(rng.uniform(wlo, whi) * 0.4, 2)
        elif rng.random() < standard_ratio:
            a, b, h = rng.choice(STANDARD_BOXES[cls])
            weight = round(rng.uniform(wlo, whi), 2)
        else:
            h = rng.randint(max(80, lo // 2), hi)
            weight = round(rng.uniform(wlo, whi), 2)
        l, w = max(a, b), min(a, b)
        return Parcel(
            id=pid, barcode=f"88{rng.randint(10**9, 10**10 - 1)}", stop_code=stop_code,
            dims=Dims(_r10(l), _r10(w), _r10(h)), weight_kg=weight, kind="poly" if poly else "box",
            fragile=(not poly) and rng.random() < fragile_ratio, size_class=cls,
        )

    n = 0
    for s in route.stops:
        for _ in range(rng.randint(*per_stop)):
            n += 1
            parcels.append(make(f"P{n:04d}", s.code))
    for i in range(n_foreign):
        parcels.append(make(f"X{i + 1:03d}", None))
    return parcels


def _r10(v: int) -> int:
    return int(round(v / 10.0)) * 10


@dataclass
class PileItem:
    parcel: Parcel
    x: float   # 더미 바닥 좌표 (m), 로봇 기준
    y: float
    base: float  # 바닥에서 아래면 높이 (m)
    top: float
    label_up: bool  # 송장이 위를 보고 있나
    covers: set[str] = field(default_factory=set)      # 내가 덮고 있는 택배
    covered_by: set[str] = field(default_factory=set)  # 나를 덮고 있는 택배


def make_pile(parcels: list[Parcel], seed: int = 0, missing: int = 0, area_m: tuple[float, float] | None = None,
              max_height_m: float = 1.3, label_up_p: float = 0.75) -> tuple[dict[str, PileItem], list[str]]:
    """뒷문 앞 바닥에 순서 없이 쌓인 더미. missing개는 더미에서 빼서 '누락'을 만든다.

    반환: (택배 id → 더미 위치, 누락된 택배 id 목록)
    """
    rng = random.Random(seed + 2000)
    if area_m is None:  # 택배 부피에 맞춰 더미 바닥 넓이를 정한다 (가로:세로 = 4:3, 평균 높이 약 0.35m)
        a = max(6.0, sum(p.dims.volume_l for p in parcels) / 1000 / 0.35)
        area_m = (round((a * 4 / 3) ** 0.5, 1), round((a * 3 / 4) ** 0.5, 1))
    order = parcels[:]
    rng.shuffle(order)
    missing_ids = [p.id for p in order if p.stop_code][:missing]
    order = [p for p in order if p.id not in missing_ids]
    cell = 0.05
    hm: dict[tuple[int, int], tuple[float, str | None]] = {}
    items: dict[str, PileItem] = {}
    ax, ay = area_m
    for p in order:
        w, d, h = p.dims.l / 1000, p.dims.w / 1000, p.dims.h / 1000
        best = None
        for _attempt in range(25):  # 여러 위치에 떨어뜨려 보고 가장 낮게 놓이는 곳 (자연스러운 더미 모양)
            cx = min(max(rng.gauss(ax / 2, ax / 4), w / 2), ax - w / 2)
            cy = min(max(rng.gauss(ay / 2, ay / 4), d / 2), ay - d / 2)
            cs = [(i, j) for i in range(int((cx - w / 2) / cell), int((cx + w / 2) / cell) + 1)
                  for j in range(int((cy - d / 2) / cell), int((cy + d / 2) / cell) + 1)]
            b = max((hm.get(c, (0.0, None))[0] for c in cs), default=0.0)
            if b + h <= max_height_m and (best is None or b < best[0] - 0.02 or (abs(b - best[0]) <= 0.02 and rng.random() < 0.5)):
                best = (b, cx, cy, cs)
        if best is None:
            raise ValueError("더미 공간 부족: area_m 또는 max_height_m을 늘리세요")
        base, cx, cy, cells = best
        below = {hm[c][1] for c in cells if c in hm and hm[c][1] and abs(hm[c][0] - base) < 1e-6}
        item = PileItem(p, cx, cy, base, base + h, label_up=rng.random() < label_up_p)
        for b in below:
            item.covers.add(b)
            items[b].covered_by.add(p.id)
        for c in cells:
            hm[c] = (base + h, p.id)
        items[p.id] = item
    # 직접 받치는 것만이 아니라 아래에 깔린 모든 택배(겹치는 면적 기준)로 덮음 관계를 넓힌다
    ids = list(items)
    for i in ids:
        a = items[i]
        for j in ids:
            if i == j:
                continue
            b = items[j]
            if b.base >= a.top - 1e-6 and _overlap(a, b):
                a.covered_by.add(j)
                b.covers.add(i)
    return items, missing_ids


def _overlap(a: PileItem, b: PileItem) -> bool:
    aw, ad = a.parcel.dims.l / 2000, a.parcel.dims.w / 2000
    bw, bd = b.parcel.dims.l / 2000, b.parcel.dims.w / 2000
    return abs(a.x - b.x) < aw + bw - 1e-6 and abs(a.y - b.y) < ad + bd - 1e-6
