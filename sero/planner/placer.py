"""놓을 자리 정하기 (온라인): 택배를 집어 든 순간 크기를 알고, 그때 자리를 정한다.

방식: 높이 지도(height map) + 후보 위치(격자·모서리). 우선순위는 "앞면이 가장 안쪽 → 가장 아래 → 가장 왼쪽"
(앞벽부터 벽을 쌓아 나오는 wall building과 같은 효과).
검사: 범위·최대 적재 높이·문 앞 여유·옆문 구역, 받침 면적, 무게 순서·비닐·파손주의, 가림 규칙.
"""
from __future__ import annotations

import math
from typing import Literal

import numpy as np
from numpy.lib.stride_tricks import sliding_window_view

from sero.core.models import Parcel, Placement, TruckSpec
from sero.core.rules import LoadingRules
from sero.planner.blocking import BlockingTracker

BLOCK = 10**6
TOL = 5  # mm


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
        side = np.zeros_like(self.hm, bool)
        if rules.side_zone.enabled:
            side[sx0:sx1, sy0:] = True
        step = max(1, rules.seed_step_mm // g)
        if region == "rear":
            self.hm[side] = BLOCK
            door = math.ceil((truck.L - truck.door_clearance) / g)
            self.hm[door:, :] = BLOCK
            seeds = {(0, j) for j in range(0, self.ny, step)} | {(i, 0) for i in range(0, self.nx, step)}
            seeds |= {(sx1, j) for j in range(sy0, self.ny, step)} | {(i, sy0) for i in range(0, sx1, step)}
        else:
            self.hm[~side] = BLOCK
            seeds = {(i, sy0) for i in range(sx0, sx1, step)} | {(sx0, j) for j in range(sy0, self.ny, step)}
        self.cands: set[tuple[int, int]] = seeds
        self.right_edges = {self.ny} | ({sy0} if region == "rear" and rules.side_zone.enabled else set())

    def _cells(self, mm: int) -> int:
        return math.ceil(mm / self.g)

    def _zmap(self, fx: int, fy: int) -> np.ndarray:
        """모든 위치(ix, iy)에 대해 바닥 높이 = 발자국 안 최대 높이. 축별 슬라이딩 최대값으로 한 번에 계산."""
        a = sliding_window_view(self.hm, fx, axis=0).max(axis=-1)
        return sliding_window_view(a, fy, axis=1).max(axis=-1)

    def find(self, p: Parcel, rank: int, zone: str, stop_code: str, load_index: int) -> Placement | None:
        r, t = self.r, self.t
        orients = [(p.dims.l, p.dims.w)]
        if r.allow_rotation and p.dims.l != p.dims.w:
            orients.append((p.dims.w, p.dims.l))
        h = p.dims.h
        step = max(1, r.search_step_mm // self.g)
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
            ok = z + h <= t.max_stack_height
            ix, iy, z = ix[ok], iy[ok], z[ok]
            zk = -z if (p.kind == "poly" and r.poly_prefer_top) else z  # 비닐은 위층·틈새 선호
            if self.region == "rear":   # 앞면(x1)이 가장 안쪽 → 아래 → 왼쪽  (앞벽부터 벽 쌓기)
                k = (ix + fx, zk, iy)
            else:                       # 옆문에서 먼 쪽 → 아래 → 앞쪽
                k = (iy, zk, ix)
            rows.append(np.stack([*k, ix, iy, z, np.full_like(ix, oi)], axis=1))
        if not rows:
            return None
        R = np.concatenate(rows)
        R = R[np.lexsort((R[:, 2], R[:, 1], R[:, 0]))]
        min_sup = r.min_support_ratio_poly if p.kind == "poly" else r.min_support_ratio
        for _k0, _k1, _k2, ix, iy, z, oi in R.tolist():
            lx, ly = orients[oi]
            fx, fy = self._cells(lx), self._cells(ly)
            sl = (slice(ix, ix + fx), slice(iy, iy + fy))
            if z > 0:
                sup = self.hm[sl] >= z - TOL
                if sup.mean() < min_sup:
                    continue
                if not self._load_ok(p, np.unique(self.top[sl][sup])):
                    continue
            c = Placement(p.id, ix * self.g, iy * self.g, z, lx, ly, h, self.region, load_index, rank, zone, stop_code)
            ok, _ = self.tracker.check(c)
            if not ok:
                continue
            self.tracker.commit(c)
            self.hm[sl] = z + h
            self.top[sl] = len(self.boxes)
            self.boxes.append((c, p))
            self.cands |= {(ix + fx, iy), (ix, iy + fy), (ix + fx, 0) if self.region == "rear" else (ix + fx, iy)}
            return c
        return None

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
