"""적재 로봇(붐 + 끝 배치기) 한 대의 동작: 택배 하나를 놓는 과정을 단계별로 계산한다.

구조: 트럭 뒤 고정 몸체 → 늘어나는 벨트 붐 → 바닥 바퀴로 받친 끝 수레 → 세로 기둥 → 좌우 슬라이드 → 벨트 판.
단계: 받기 → 올리기 → 옆으로 → 앞으로 넣기 → 판 빼기(택배는 제자리) → 뒤로 → 가운데로 → 내리기.
좌표 (m): X 뒷문(0) → 앞벽(L), Y 짐칸 바닥에서 높이, Z 가운데(0) 기준 좌우. 수레 위치 = 기둥의 X.
"""
from __future__ import annotations

from dataclasses import dataclass, field

TRAY = 0.60          # 벨트 판 길이 (접었을 때)
GAP = 0.10           # 기둥과 앞에 쌓인 택배 사이 여유
HOVER = 0.04         # 판 두께 + 여유: 받치는 면보다 이만큼 위로 들어감
HOME_Y = 0.12        # 벨트 윗면 높이


@dataclass
class Pose:
    cart: float = 0.0    # 기둥 X
    y: float = HOME_Y    # 판 윗면 높이
    z: float = 0.0       # 판 좌우
    ext: float = 0.0     # 판이 기둥에서 더 나온 길이


@dataclass
class Cycle:
    parcel_id: str
    t0: float
    t1: float
    phases: list[tuple[str, float, Pose]] = field(default_factory=list)   # (이름, 끝나는 시각, 끝 자세)


class LoaderArm:
    def __init__(self, truck, cfg: dict, corridor_mm):
        self.L, self.W = truck.L / 1000, truck.W / 1000
        self.c = cfg
        self.corridor = corridor_mm
        self.front = 0               # 통로에 놓인 택배의 가장 문 쪽 면 (앞벽 기준 mm)
        self.pose = Pose()

    def place(self, p, t0: float) -> Cycle:
        c, o = self.c, self.pose
        tip = self.L - p.x / 1000                                           # 판 끝이 가야 할 곳
        # 넣을 때 기둥 위치: 앞 택배에 안 닿고, 판(접어도 0.6m)이 자리를 지나쳐 안쪽 택배를 파고들지 않게
        stop = min(self.L - p.x1 / 1000 - GAP, self.L - self.front / 1000 - GAP, tip - TRAY)
        ext = max(0.0, tip - stop - TRAY)
        back = stop - TRAY                                                  # 좌우로 움직일 때 기둥 위치
        y, z = p.z / 1000 + HOVER, (p.y + p.dy / 2) / 1000 - self.W / 2
        cyc = Cycle(p.parcel_id, t0, t0)
        t = t0

        def step(name, dur, cart=None, yy=None, zz=None, e=None):
            nonlocal t, o
            o = Pose(o.cart if cart is None else cart, o.y if yy is None else yy, o.z if zz is None else zz, o.ext if e is None else e)
            t += dur
            cyc.phases.append((name, t, o))

        step("받기", c["receive_s"])
        lift = abs(y - o.y) / c["lift_mps"]
        step("올리기", max(lift, abs(back - o.cart) / c["cart_mps"]) + c["settle_s"], cart=back, yy=y)
        step("옆으로", abs(z) / c["lateral_mps"], zz=z)
        step("앞으로 넣기", max(TRAY / c["cart_mps"], ext / c["extend_mps"]) + c["settle_s"], cart=stop, e=ext)
        step("판 빼기", p.dx / 1000 / c["unload_mps"] + c["settle_s"], cart=stop, e=ext - p.dx / 1000)
        step("뒤로", max(TRAY / c["cart_mps"], abs(o.ext) / c["extend_mps"]), cart=back, e=0.0)
        step("가운데로", abs(z) / c["lateral_mps"], zz=0.0)
        step("내리기", abs(y - HOME_Y) / c["lift_mps"], yy=HOME_Y)
        if p.y < self.corridor[1] and self.corridor[0] < p.y1:
            self.front = max(self.front, p.x1)
        self.pose, cyc.t1 = o, t
        return cyc


def load_only(res, truck, robot) -> list[Cycle]:
    """택배가 싣는 순서대로 벨트에 끊이지 않고 온다고 보고, 적재 로봇만의 시간표."""
    arm = LoaderArm(truck, robot.cfg["placer"], robot.cfg["access"]["corridor_mm"])
    out, t = [], 0.0
    for p in sorted((p for p in res.placements if p.door == "rear"), key=lambda p: p.load_index):
        out.append(arm.place(p, t))
        t = out[-1].t1
    return out
