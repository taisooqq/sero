"""검증기: 플래너와 독립적으로 최종 배치를 다시 검사한다 (플래너 버그를 잡기 위함)."""
from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

from sero.core.models import Parcel, Placement, TruckSpec
from sero.core.rules import LoadingRules
from sero.planner.blocking import _ov, blocks, zone_idx
from sero.planner.session import PlanResult, is_small


@dataclass
class Report:
    errors: list[str] = field(default_factory=list)
    metrics: dict[str, float] = field(default_factory=dict)

    @property
    def ok(self) -> bool:
        return not self.errors


def blocking_counts(pl: list[Placement]) -> dict[str, int]:
    """택배마다: 꺼낼 때 먼저 치워야 하는 (나중 배송) 택배 수."""
    return {p.parcel_id: sum(1 for q in pl if q.door == p.door and q.rank > p.rank and blocks(q, p)) for p in pl}


def verify(res: PlanResult, truck: TruckSpec, rules: LoadingRules, parcels: list[Parcel]) -> Report:
    rep = Report()
    err = rep.errors.append
    pl = res.placements
    P = {p.id: p for p in parcels}
    t = truck

    for c in pl:
        p = P[c.parcel_id]
        if sorted((c.dx, c.dy)) != sorted((p.dims.l, p.dims.w)) or c.dz != p.dims.h:
            err(f"{c.parcel_id}: 크기 불일치")
        if c.x < 0 or c.y < 0 or c.z < 0 or c.x1 > t.L or c.y1 > t.W:
            err(f"{c.parcel_id}: 짐칸 밖")
        if c.z1 > t.max_stack_height:
            err(f"{c.parcel_id}: 최대 적재 높이 초과 ({c.z1}mm)")
        if c.door == "rear" and rules.robot_reach.enabled and c.z1 > rules.robot_reach.limit(c.x) + 1:
            err(f"{c.parcel_id}: 로봇이 닿는 높이 초과 (깊이 {c.x}mm, 높이 {c.z1}mm)")
        if c.x1 > t.L - t.door_clearance:
            err(f"{c.parcel_id}: 문 앞 여유 공간 침범")
        in_side = c.x < t.side_x1 and c.x1 > t.side_x0 and c.y1 > t.side_y0
        if rules.side_zone.enabled and c.door == "rear" and in_side:
            err(f"{c.parcel_id}: 뒷문 택배가 옆문 구역 침범")
        if c.door == "side" and not is_small(p, rules):
            err(f"{c.parcel_id}: 옆문 구역에 소형이 아닌 택배")

    # 겹침
    for i, a in enumerate(pl):
        for b in pl[i + 1:]:
            if _ov(a.x, a.x1, b.x, b.x1) and _ov(a.y, a.y1, b.y, b.y1) and _ov(a.z, a.z1, b.z, b.z1):
                err(f"{a.parcel_id}↔{b.parcel_id}: 겹침")

    # 받침·무게 순서 (적재 순서대로 다시 계산)
    for c in pl:
        if c.z == 0:
            continue
        p = P[c.parcel_id]
        under = [q for q in pl if q.z1 == c.z and _ov(q.x, q.x1, c.x, c.x1) and _ov(q.y, q.y1, c.y, c.y1)]
        area = sum((min(q.x1, c.x1) - max(q.x, c.x)) * (min(q.y1, c.y1) - max(q.y, c.y)) for q in under)
        need = rules.min_support_ratio_poly if p.kind == "poly" else rules.min_support_ratio
        if area / (c.dx * c.dy) < need - 0.03:  # 격자 반올림 허용
            err(f"{c.parcel_id}: 받침 면적 부족 ({area / (c.dx * c.dy):.0%})")
        for q in under:
            if q.load_index > c.load_index:
                err(f"{c.parcel_id}: 받치는 택배보다 먼저 실림")
            Q = P[q.parcel_id]
            if Q.kind == "poly" and p.kind == "box" and p.weight_kg > rules.poly_support_max_kg:
                err(f"{c.parcel_id}: 비닐 {q.parcel_id} 위에 무거운 상자")
            if rules.fragile_no_load and Q.fragile:
                err(f"{c.parcel_id}: 파손주의 {q.parcel_id} 위에 놓임")
            if p.weight_kg > Q.weight_kg * rules.heavy_on_light_factor + rules.heavy_on_light_margin_kg:
                err(f"{c.parcel_id}: 가벼운 {q.parcel_id} 위에 무거운 택배")

    # 문 쪽에서 넣을 수 있었나 (적재 순서대로 다시 확인)
    a = rules.access
    rear = sorted((c for c in pl if c.door == "rear"), key=lambda c: c.load_index)
    for i, c in enumerate(rear):
        prior = rear[:i]
        if a.lane_clear and any(q.x1 > c.x1 + 20 and _ov(q.y, q.y1, c.y, c.y1) and q.y1 - c.y > 10 and c.y1 - q.y > 10
                                and q.z1 > c.z + 10 and q.x >= c.x1 - 10 for q in prior):
            err(f"{c.parcel_id}: 넣는 길이 이미 쌓은 택배에 막힘")
        if a.max_base_mm is not None and c.z > a.max_base_mm:
            err(f"{c.parcel_id}: 밑면 {c.z}mm — 팔이 천장 아래로 들어갈 수 없는 높이")
        if a.corridor_mm:
            front = max((q.x1 for q in prior if _ov(q.y, q.y1, *a.corridor_mm)), default=0)
            if front - c.x1 > a.max_overreach_mm + 10:
                err(f"{c.parcel_id}: 붐 통로가 막혀 닿지 않음 ({front - c.x1}mm)")
            if a.sweep_clear:
                cart, y0, y1 = max(front, c.x1), min(c.y, a.corridor_mm[0]), max(c.y1, a.corridor_mm[1])
                if any(q.x1 > cart + 20 and _ov(q.y + 10, q.y1 - 10, y0, y1) and q.z1 > c.z + 10 for q in prior):
                    err(f"{c.parcel_id}: 배치기가 좌우로 움직이는 길이 막힘")

    # 권역 순서 (반드시) · 가림 한도
    for p in pl:
        for q in pl:
            if q.door == p.door and q.rank > p.rank and zone_idx(q.zone) > zone_idx(p.zone) and blocks(q, p):
                err(f"권역 순서 위반: {q.zone}권역 {q.parcel_id}가 {p.zone}권역 {p.parcel_id}를 가림")
    bc = blocking_counts(pl)
    for pid, n in bc.items():
        if n > rules.max_blocking:
            err(f"{pid}: 가림 {n}개 > 한도 {rules.max_blocking}")

    weight = sum(P[c.parcel_id].weight_kg for c in pl)
    if weight > t.max_payload_kg:
        err(f"적재 중량 초과 ({weight:.0f}kg)")

    vol = sum(c.dx * c.dy * c.dz for c in pl) / 1e9
    # 쌓인 부분 밀도: 상자 부피 / (각 바닥 칸의 맨 위 높이까지의 부피). 박스 밑 빈틈이 얼마나 되는지
    g = 10
    top = np.zeros((t.L // g + 1, t.W // g + 1), np.int32)
    for c in pl:
        sl = (slice(c.x // g, c.x1 // g), slice(c.y // g, c.y1 // g))
        top[sl] = np.maximum(top[sl], c.z1)
    envelope = top.sum() * g * g / 1e9
    cap = t.L * t.W * t.max_stack_height / 1e9
    n = len(pl)
    # 로봇이 닿는 부피 기준 채움률 (팔이 못 닿는 윗공간은 빼고 계산)
    if rules.robot_reach.enabled:
        xs = np.arange(0, t.L - t.door_clearance, 10)
        hs = np.minimum(rules.robot_reach.limit(xs), t.max_stack_height)
        reach_cap = float(hs.sum()) * 10 * t.W / 1e9
    else:
        reach_cap = cap
    est_h = res.est_time_s / 3600
    rep.metrics = {
        "parcels_total": len([p for p in parcels if p.stop_code]),
        "loaded": n,
        "unplaced": len(res.unplaced),
        "volume_m3": round(vol, 2),
        "fill_ratio": round(vol / cap, 3),
        "stack_density": round(vol / envelope, 3) if envelope else 0.0,
        "reachable_fill": round(vol / reach_cap, 3),
        "weight_kg": round(weight, 1),
        "blocking_max": max(bc.values(), default=0),
        "blocking_avg": round(float(np.mean(list(bc.values()))) if bc else 0.0, 2),
        "relocations": res.counts.get("relocate", 0) + res.counts.get("reject", 0),
        "label_reads": res.counts.get("read_label", 0),
        "human_interventions": sum(e.level != "info" for e in res.exceptions),
        "est_minutes": round(res.est_time_s / 60, 1),
        "parcels_per_hour": round(n / est_h, 1) if est_h else 0.0,
    }
    return rep
