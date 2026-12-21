"""현장 배치와 집는 로봇의 이동: 더미·임시 자리·벨트 입구·옆문의 위치, 이동 거리.

월드 좌표 (m): X = 뒷문(0) → 앞벽(L), Y = 높이, Z = 폭 (트럭 가운데 = 0). 더미·로봇은 X < 0.
집는 로봇은 더미를 한 바퀴 도는 사각 길(track) 위로 다니고, 팔이 닿으면 움직이지 않는다.
"""
from __future__ import annotations

import math

PILE_X0 = -1.9        # 더미의 트럭 쪽 가장자리
TRACK = 0.4           # 더미 가장자리에서 이동 길까지
ENTRY_X = -0.95       # 벨트 입구
BELT_Y = 0.90         # 벨트 윗면 높이 (짐칸 바닥 0.78m + 붐 두께)
SLOT = 0.62           # 임시 자리 간격


class Site:
    def __init__(self, pile: dict, truck):
        self.pile, self.truck = pile, truck
        self.ax = max((i.x + i.parcel.dims.l / 2000 for i in pile.values()), default=1.0)
        self.ay = max((i.y + i.parcel.dims.w / 2000 for i in pile.values()), default=1.0)
        x1, x0 = PILE_X0 + TRACK, PILE_X0 - self.ay - TRACK
        z1 = self.ax / 2 + TRACK
        self.corners = [(x1, -z1), (x1, z1), (x0, z1), (x0, -z1)]
        self.perim = 2 * (x1 - x0) + 4 * z1
        n = int(self.perim / 0.1)
        self.track = [self.at(i * self.perim / n) for i in range(n)]
        self.s = [i * self.perim / n for i in range(n)]
        # 임시 자리: 이동 길 바깥 양옆. 벨트 입구에 가까운 줄부터
        self.free = [(PILE_X0 - r * SLOT, side * (z1 + 0.65 + c * 0.55)) for c in range(14) for r in range(int(self.ay / SLOT) + 2) for side in (1, -1)]
        self.reject = [(x0 - 0.7 - 0.6 * (k // 5), -z1 + 0.6 * (k % 5)) for k in range(40)]
        self.side_gate = (x1, z1)      # 옆문으로 갈 때 길에서 빠져나가는 모퉁이

    def at(self, s: float) -> tuple[float, float]:
        s %= self.perim
        for a, b in zip(self.corners, self.corners[1:] + self.corners[:1]):
            d = math.dist(a, b)
            if s <= d:
                f = s / d
                return a[0] + (b[0] - a[0]) * f, a[1] + (b[1] - a[1]) * f
            s -= d
        return self.corners[0]

    def pile_pos(self, pid: str) -> tuple[float, float]:
        it = self.pile[pid]
        return PILE_X0 - it.y, it.x - self.ax / 2

    def stand(self, target: tuple[float, float], cur: float, reach: float) -> tuple[float, tuple[float, float]]:
        """target에 팔이 닿는 자리. 반환: (길 위 위치 s, 실제로 서는 점).

        길 위에서 닿는 곳 중 cur에서 가장 가까운 곳. 길에서 안 닿으면(더미 한가운데 등)
        가장 가까운 길 위 점에서 모자란 만큼 길을 벗어나 다가간다. 더미에 길이 나 있다고 보는 가정이다.
        """
        best = None
        for s, p in zip(self.s, self.track):
            if math.dist(p, target) <= reach:
                d = abs(s - cur % self.perim)
                d = min(d, self.perim - d)
                if best is None or d < best[1]:
                    best = (s, d, p)
        if best:
            return best[0], best[2]
        s, p = min(zip(self.s, self.track), key=lambda q: math.dist(q[1], target))
        f = 1 - reach / math.dist(p, target)
        return s, (p[0] + (target[0] - p[0]) * f, p[1] + (target[1] - p[1]) * f)

    def path(self, s0: float, s1: float) -> list[tuple[float, float]]:
        """길을 따라 s0 → s1 (가까운 쪽으로). 모퉁이를 포함한 점 목록."""
        d = (s1 - s0) % self.perim
        if d > self.perim / 2:
            d -= self.perim
        n = max(1, int(abs(d) / 0.3))
        return [self.at(s0 + d * i / n) for i in range(n + 1)]
