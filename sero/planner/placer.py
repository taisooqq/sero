"""놓을 자리 정하기 (온라인): 택배를 집어 든 순간 크기를 알고, 그때 자리를 정한다.

방식: 높이 지도(height map) + 후보 위치(격자·모서리). 우선순위는 "앞면이 가장 안쪽 → 가장 아래 → 가장 왼쪽"
(앞벽부터 벽을 쌓아 나오는 wall building과 같은 효과).
검사: 범위·최대 적재 높이·문 앞 여유·옆문 구역, 받침 면적, 무게 순서·비닐·파손주의, 가림 규칙.
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Literal

import numpy as np
from numpy.lib.stride_tricks import sliding_window_view

from sero.core.models import Parcel, Placement, TruckSpec
from sero.core.rules import LoadingRules
from sero.planner.blocking import BlockingTracker

BLOCK = 10**6
TOL = 5  # mm


@dataclass
class Option:
    placement: Placement
    parcel: Parcel
    gap_mm: int   # 상자 밑 평균 빈 높이 (mm)

    def cost(self, band_mm: int) -> tuple[int, int]:
        """작을수록 좋은 자리: 안쪽 벽 구간 → 빈틈 적음."""
        return (self.placement.x1 // band_mm, self.gap_mm)


class Placer:
    def __init__(self, truck: TruckSpec, rules: LoadingRules, region: Literal["rear", "side"], tracker: BlockingTracker):
        self.t, self.r, self.region, self.tracker = truck, rules, region, tracker
        g = self.g = rules.grid_mm
        self.nx, self.ny = math.ceil(truck.L / g), math.ceil(truck.W / g)
        self.hm = np.zeros((self.nx, self.ny), np.int32)
        self.top = np.full((self.nx, self.ny), -1, np.int32)
        self.boxes: list[tuple[Placement, Parcel]] = []
        sx0, sx1 = truck.side_x0 // g, math.ceil(truck.side_x1 / g)
        sy0 = truck.side_y0 // g
        self.door = math.ceil((truck.L - truck.door_clearance) / g)
        side = np.zeros_like(self.hm, bool)
        if rules.side_zone.enabled:
            side[sx0:sx1, sy0:] = True
        step = max(1, rules.seed_step_mm // g)
        if region == "rear":
            self.hm[side] = BLOCK
            self.hm[self.door:, :] = BLOCK
            seeds = {(0, j) for j in range(0, self.ny, step)} | {(i, 0) for i in range(0, self.nx, step)}
            seeds |= {(sx1, j) for j in range(sy0, self.ny, step)} | {(i, sy0) for i in range(0, sx1, step)}
        else:
            self.hm[~side] = BLOCK
            seeds = {(i, sy0) for i in range(sx0, sx1, step)} | {(sx0, j) for j in range(sy0, self.ny, step)}
        self.cands: set[tuple[int, int]] = seeds
        # 칸(x)마다 놓을 수 있는 최대 높이: 차량 최대 적재 높이와 로봇 팔 한계 중 낮은 쪽 (뒷문 적재만)
        lim = np.full(self.nx, truck.max_stack_height, np.int64)
        if region == "rear" and rules.robot_reach.enabled:
            lim = np.minimum(lim, rules.robot_reach.limit(np.arange(self.nx) * g).astype(np.int64))
        self.height_limit = lim
        self.right_edges = {self.ny} | ({sy0} if region == "rear" and rules.side_zone.enabled else set())

    def _cells(self, mm: int) -> int:
        return math.ceil(mm / self.g)

    def _zmap(self, fx: int, fy: int) -> np.ndarray:
        """모든 위치(ix, iy)에 대해 바닥 높이 = 발자국 안 최대 높이. 축별 슬라이딩 최대값으로 한 번에 계산."""
        a = sliding_window_view(self.hm, fx, axis=0).max(axis=-1)
        return sliding_window_view(a, fy, axis=1).max(axis=-1)

    def find(self, p: Parcel, rank: int, zone: str, stop_code: str, load_index: int) -> Placement | None:
        """자리를 찾아 바로 놓는다."""
        opt = self.propose(p, rank, zone, stop_code, load_index)
        return self.commit(opt) if opt else None

    def propose(self, p: Parcel, rank: int, zone: str, stop_code: str, load_index: int) -> "Option | None":
        """놓지 않고 가장 좋은 자리만 찾는다 (여러 택배를 비교할 때)."""
        r, t = self.r, self.t
        orients = [(p.dims.l, p.dims.w)]
        if r.allow_rotation and p.dims.l != p.dims.w:
            orients.append((p.dims.w, p.dims.l))
        h = p.dims.h
        step = max(1, r.search_step_mm // self.g)
        S = np.zeros((self.nx + 1, self.ny + 1), np.int64)   # 높이 지도 적분 영상 → 발자국 안 높이 합을 한 번에
        S[1:, 1:] = np.minimum(self.hm, t.H).cumsum(0).cumsum(1)
        rows = []  # (key0, key1, key2, ix, iy, z, orient)
        for oi, (lx, ly) in enumerate(orients):
            fx, fy = self._cells(lx), self._cells(ly)
            if fx > self.nx or fy > self.ny:
                continue
            zm = self._zmap(fx, fy)
            mx, my = zm.shape
            # 후보 위치: 촘촘한 격자 + 놓인 택배 모서리 + 벽에 붙는 자리
            gi, gj = np.meshgrid(np.arange(0, mx, step), np.arange(0, my, step), indexing="ij")
            pts = {(int(i), int(j)) for i, j in zip(gi.ravel(), gj.ravel())}
            xs = {c[0] for c in self.cands}
            pts |= self.cands | {(i, j - fy) for (i, j) in self.cands}
            pts |= {(i, e - fy) for i in xs for e in self.right_edges}
            pts |= {(mx - 1, j) for j in range(0, my, step)}
            arr = np.array([q for q in pts if 0 <= q[0] < mx and 0 <= q[1] < my], np.int64)
            ix, iy = arr[:, 0], arr[:, 1]
            z = zm[ix, iy]
            lim = self.height_limit[ix]
            ok = z + h <= lim
            ix, iy, z = ix[ok], iy[ok], z[ok]
            zk = -z if (p.kind == "poly" and r.poly_prefer_top) else z  # 비닐은 위층·틈새 선호
            # 틈: 상자 밑에 생기는 빈 공간 (칸 수 × mm). 작을수록 빈틈 없이 맞는 자리
            under = S[ix + fx, iy + fy] - S[ix, iy + fy] - S[ix + fx, iy] + S[ix, iy]
            gap = z * fx * fy - under
            if self.region == "rear":   # 앞면(x1)이 가장 안쪽 → 아래 → 왼쪽  (앞벽부터 벽 쌓기)
                k = (ix + fx, zk, iy)
            else:                       # 옆문에서 먼 쪽 → 아래 → 앞쪽
                k = (iy, zk, ix)
            rows.append(np.stack([*k, ix, iy, z, np.full_like(ix, oi), gap // (fx * fy)], axis=1))
        if not rows:
            return None
        R = np.concatenate(rows)
        R = R[np.lexsort((R[:, 2], R[:, 1], R[:, 0]))]
        min_sup = r.min_support_ratio_poly if p.kind == "poly" else r.min_support_ratio
        for _k0, _k1, _k2, ix, iy, z, oi, gap in R.tolist():
            lx, ly = orients[oi]
            fx, fy = self._cells(lx), self._cells(ly)
            sl = (slice(ix, ix + fx), slice(iy, iy + fy))
            if z > 0:
                sup = self.hm[sl] >= z - TOL
                if sup.mean() < min_sup:
                    continue
                if not self._load_ok(p, np.unique(self.top[sl][sup])):
                    continue
            if not self._access_ok(ix, fx, iy, fy, z):
                continue
            c = Placement(p.id, ix * self.g, iy * self.g, z, lx, ly, h, self.region, load_index, rank, zone, stop_code)
            ok, _ = self.tracker.check(c)
            if not ok:
                continue
            return Option(c, p, gap)
        return None

    def commit(self, o: "Option") -> Placement:
        c, p = o.placement, o.parcel
        ix, iy = c.x // self.g, c.y // self.g
        fx, fy = self._cells(c.dx), self._cells(c.dy)
        sl = (slice(ix, ix + fx), slice(iy, iy + fy))
        self.tracker.commit(c)
        self.hm[sl] = c.z + c.dz
        self.top[sl] = len(self.boxes)
        self.boxes.append((c, p))
        self.cands |= {(ix + fx, iy), (ix, iy + fy), (ix + fx, 0) if self.region == "rear" else (ix + fx, iy)}
        return c

    def _access_ok(self, ix: int, fx: int, iy: int, fy: int, z: int) -> bool:
        """문 쪽에서 넣을 수 있나: 넣는 길에 더 높은 택배가 없고, 붐 수레가 설 바닥이 가까이 있음."""
        a = self.r.access
        if self.region != "rear":
            return True
        if a.max_base_mm is not None and z > a.max_base_mm:
            return False
        if a.lane_clear and (self.hm[ix + fx:self.door, iy:iy + fy] > z + TOL).any():
            return False
        if a.corridor_mm:
            front = max((c.x1 for c, _ in self.boxes if c.y < a.corridor_mm[1] and c.y1 > a.corridor_mm[0]), default=0)
            if front - (ix + fx) * self.g > a.max_overreach_mm:
                return False
            if a.sweep_clear:
                cart = max(ix + fx, math.ceil(front / self.g))
                y0, y1 = min(iy, a.corridor_mm[0] // self.g), max(iy + fy, math.ceil(a.corridor_mm[1] / self.g))
                area = self.hm[cart:self.door, y0:y1]
                if (area[area < BLOCK] > z + TOL).any():
                    return False
        return True

    def _load_ok(self, p: Parcel, supporters: np.ndarray) -> bool:
        r = self.r
        for s in supporters:
            if s < 0:
                continue
            _, q = self.boxes[int(s)]
            if r.fragile_no_load and q.fragile:
                return False
            if q.kind == "poly" and p.kind == "box" and p.weight_kg > r.poly_support_max_kg:
                return False
            if p.weight_kg > q.weight_kg * r.heavy_on_light_factor + r.heavy_on_light_margin_kg:
                return False
        return True
