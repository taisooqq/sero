"""가림(blocking) 계산: 기사가 택배 p를 꺼낼 때 먼저 치워야 하는 택배 수.

q가 p를 가린다 = q가 p보다 나중에 배송되고(아직 차에 남아 있고),
  - p와 문 사이 통로에 있거나 (뒷문: x 방향 / 옆문: y 방향, 높이·폭이 겹침)
  - p 위에 올라가 있음
"""
from __future__ import annotations

from sero.core.models import ZONES, Placement

EPS = 1


def _ov(a0: int, a1: int, b0: int, b1: int) -> bool:
    return a0 < b1 - EPS and b0 < a1 - EPS


def blocks(q: Placement, p: Placement) -> bool:
    """q가 (꺼내야 하는) p를 가리는가. 같은 문 기준 택배끼리만 비교한다."""
    on_top = q.z >= p.z1 - EPS and _ov(q.x, q.x1, p.x, p.x1) and _ov(q.y, q.y1, p.y, p.y1)
    if p.door == "rear":
        front = q.x >= p.x1 - EPS and _ov(q.y, q.y1, p.y, p.y1) and _ov(q.z, q.z1, p.z, p.z1)
    else:  # 옆문은 y = W 쪽
        front = q.y >= p.y1 - EPS and _ov(q.x, q.x1, p.x, p.x1) and _ov(q.z, q.z1, p.z, p.z1)
    return on_top or front


def zone_idx(z: str) -> int:
    return ZONES.index(z)


class BlockingTracker:
    """배치할 때마다 가림 규칙을 검사한다.

    - 다른 권역(나중 권역)이 앞 권역 택배를 가리면 즉시 불가 (권역 순서는 반드시)
    - 같은 권역 안에서는 택배마다 가림 수 ≤ max_blocking
    """

    def __init__(self, max_blocking: int):
        self.max_blocking = max_blocking
        self.items: list[Placement] = []
        self.count: dict[str, int] = {}

    def check(self, c: Placement) -> tuple[bool, list[str]]:
        own = 0
        bumped: list[str] = []
        for q in self.items:
            if q.door != c.door or q.rank == c.rank:
                continue
            if q.rank > c.rank and blocks(q, c):          # 이미 실린 나중 배송 택배가 c를 가림
                if zone_idx(q.zone) > zone_idx(c.zone):
                    return False, []
                own += 1
            elif q.rank < c.rank and blocks(c, q):        # c가 먼저 배송될 q를 가림
                if zone_idx(c.zone) > zone_idx(q.zone):
                    return False, []
                if self.count[q.parcel_id] + 1 > self.max_blocking:
                    return False, []
                bumped.append(q.parcel_id)
        if own > self.max_blocking:
            return False, []
        c_count = own
        self._pending = (c, c_count, bumped)
        return True, bumped

    def commit(self, c: Placement) -> None:
        pc, own, bumped = self._pending
        assert pc is c
        self.items.append(c)
        self.count[c.parcel_id] = own
        for b in bumped:
            self.count[b] += 1
