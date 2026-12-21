"""일체형 로봇의 집기 쪽: 몸체 기둥에 달린 타워팔 (수평 회전 + 운반차 + 위아래).

팔이 수평으로만 돌아서 택배 무게는 모터가 아니라 기둥과 베어링이 받는다. 더미는 위에서만 집을 수 있으므로 이 움직임으로 충분하다.
같은 시간에 앞쪽에서는 붐 끝 배치기(loader.py)가 짐칸에 놓는다.
좌표 (m): X 뒷문(0), 더미는 X < 0. Z 가운데(0). 높이는 땅 기준.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field

from sero.planner.loader import LoaderArm

PILE_X0 = -2.75      # 더미의 로봇 쪽 가장자리 (일체형)
BELT_Y = 0.90        # 벨트 윗면 높이 (짐칸 바닥 0.78 + 0.12)
CLEAR = 0.10         # 옮기는 택배 밑면과 더미 꼭대기 사이 여유
CELL = 0.30          # 임시 자리 후보 간격


@dataclass
class Key:
    t: float
    th: float        # 팔 방향 (rad, 0 = 트럭 반대쪽)
    r: float         # 기둥에서 집는 머리까지
    y: float         # 집는 머리(흡착면) 높이
    hold: str | None
    by: float = 2.45     # 팔 아래면 높이 (단일 팔은 바뀜)
    tray: float = 0.0    # 벨트 판: 0 = 접힘, 1 = 택배 밑에 들어감


@dataclass
class JibRun:
    total_s: float
    events: list
    keys: list[Key]
    cycles: list
    picker_busy_s: float
    placer_busy_s: float
    wait_s: float
    out_of_reach: list[str] = field(default_factory=list)
    no_slot: int = 0


class Jib:
    def __init__(self, pile: dict, cfg: dict, pile_x0: float = PILE_X0):
        self.c, self.pile = cfg, pile
        side = cfg.get("pile_side", False)    # 더미를 로봇 뒤가 아니라 옆(왼쪽)에 둠 → 트럭까지 90°만 돈다
        self.mx, self.mz = cfg["mast"]
        self.ax = max((i.x + i.parcel.dims.l / 2000 for i in pile.values()), default=1.0)
        self.pos, self.base, self.far = {}, {}, []
        for pid, it in pile.items():
            x, z = (it.x - self.ax / 2 + self.mx - 0.3, -(1.0 + it.y)) if side else (pile_x0 - it.y, it.x - self.ax / 2)
            r = math.hypot(x - self.mx, z - self.mz)
            if r > cfg["reach_m"]:      # 안 닿는 택배는 사람이 안쪽으로 밀어 준다고 보고 따로 센다
                self.far.append(pid)
                f = cfg["reach_m"] / r
                x, z = self.mx + (x - self.mx) * f, self.mz + (z - self.mz) * f
            self.pos[pid], self.base[pid] = (x, z), it.base
        self.in_pile = set(pile)
        self.buffer: set[str] = set()
        R = cfg["reach_m"]
        n = int(R / CELL) + 1
        self.cells = [(self.mx + i * CELL, self.mz + j * CELL) for i in range(-n, n + 1) for j in range(-n, n + 1)]
        self.cells = [(x, z) for x, z in self.cells if cfg["reach_min_m"] + .3 <= math.hypot(x - self.mx, z - self.mz) <= R
                      and x < -0.8 and not (x > pile_x0 and abs(z) < 1.35) and not (side and abs(z - self.mz) < 0.8 and x > self.mx - 0.8)]   # 트럭·로봇 몸체 자리 빼기

    def polar(self, p):
        return math.atan2(p[1] - self.mz, -(p[0] - self.mx)), math.hypot(p[0] - self.mx, p[1] - self.mz)

    def h(self, pid):
        return self.pile[pid].parcel.dims.h / 1000

    def clear_y(self) -> float:
        """옮기는 택배 밑면이 지나갈 높이: 지금 더미·벨트·임시 자리 중 가장 높은 것보다 위."""
        tops = [self.base[i] + self.h(i) for i in self.in_pile | self.buffer]
        return max([BELT_Y, *tops]) + CLEAR

    def slot(self, pid, near):
        """옆으로 치울 자리: 남은 더미·이미 둔 택배와 안 겹치는 바닥 중 가장 빨리 갈 수 있는 곳."""
        d = self.pile[pid].parcel.dims
        hx, hz = d.w / 2000 + .03, d.l / 2000 + .03
        busy = []
        for i in self.in_pile | self.buffer:
            if i != pid:
                e = self.pile[i].parcel.dims
                busy.append((*self.pos[i], e.w / 2000, e.l / 2000))
        best = None
        for c in self.cells:
            if any(abs(c[0] - x) < hx + a and abs(c[1] - z) < hz + b for x, z, a, b in busy):
                continue
            m = self.swing(self.polar(near), self.polar(c))
            if best is None or m < best[0]:
                best = (m, c)
        return best[1] if best else None

    def swing(self, a, b) -> float:
        w = min(self.c["slew_rad_s"], self.c["tip_mps"] / max(a[1], b[1], .5))
        return max(abs(a[0] - b[0]) / w, abs(a[1] - b[1]) / self.c["trolley_mps"])


def simulate_integrated(res, truck, robot, pile: dict) -> JibRun:
    from sero.planner.timing import Event
    c, belt = robot.cfg["jib"], robot.cfg["belt"]
    jib = Jib(pile, c)
    arm = LoaderArm(truck, robot.cfg["placer"], robot.cfg["access"]["corridor_mm"])
    placed = {p.parcel_id: p for p in res.placements}
    entry = (belt["entry_x"], 0.0)
    keys = [Key(0.0, 0.0, 1.5, 1.9, None)]
    ev, cycles, takes = [], [], []
    placer_free = busy_q = wait = 0.0
    held, no_slot, work = None, 0, 0.0

    def add(dt, th=None, r=None, y=None, hold="same"):
        k = keys[-1]
        keys.append(Key(k.t + dt, k.th if th is None else th, k.r if r is None else r, k.y if y is None else y, k.hold if hold == "same" else hold))

    def hoist(y):
        add(abs(y - keys[-1].y) / c["hoist_mps"], y=y)

    def travel(p):
        a, b = (keys[-1].th, keys[-1].r), jib.polar(p)
        d = jib.swing(a, b)
        if d:
            add(d + c["settle_s"], th=b[0], r=b[1])

    def grab(pid):
        top = jib.base[pid] + jib.h(pid)
        hoist(max(keys[-1].y, jib.clear_y()))
        travel(jib.pos[pid])
        hoist(top)
        add(c["grab_s"] + c["hook_s"], hold=pid)
        jib.in_pile.discard(pid)
        jib.buffer.discard(pid)
        hoist(jib.clear_y() + jib.h(pid))

    def drop(pid, p, y, gate=None):
        nonlocal wait
        travel(p)
        if gate is not None and gate > keys[-1].t:      # 벨트 자리가 날 때까지 매단 채 기다림
            wait += gate - keys[-1].t
            add(gate - keys[-1].t)
        hoist(y + jib.h(pid))
        add(c["release_s"], hold=None)
        jib.pos[pid], jib.base[pid] = p, y

    for n, a in enumerate(res.actions):
        pid, t0 = a.parcel_id, keys[-1].t
        if a.kind == "scan":
            s = c["scan_s"]
            add(s * .25, th=-1.2, r=2.5)
            add(s * .5, th=1.2)
            add(s * .25, th=0.0)
            ev.append(Event("jib", "scan", None, t0, keys[-1].t))
            continue
        if a.kind == "reposition":
            continue
        if held != pid:
            grab(pid)
        held = None
        if a.kind == "read_label":
            add(c["inspect_s"])
            if n + 1 < len(res.actions) and res.actions[n + 1].parcel_id == pid:
                held = pid
            else:
                drop(pid, jib.pos[pid], jib.base[pid])
                jib.in_pile.add(pid)
            ev.append(Event("jib", "read_label", pid, t0, keys[-1].t))
            continue
        if a.kind in ("relocate", "reject"):
            p = jib.slot(pid, jib.pos[pid])
            if p is None:                                # 자리가 없으면 사람이 받아 둔다고 보고 센다
                no_slot += 1
                p = jib.pos[pid]
            drop(pid, p, 0.0)
            jib.buffer.add(pid)
            ev.append(Event("jib", a.kind, pid, t0, keys[-1].t))
            continue
        gate = takes[len(takes) - belt["capacity"]] if len(takes) >= belt["capacity"] else None
        drop(pid, entry, BELT_Y, gate)
        t = keys[-1].t
        ev.append(Event("jib", "pick", pid, t0, t))
        arrive = t + max(0.2, arm.pose.cart - .5 - entry[0]) / belt["speed_mps"]
        ev.append(Event("belt", "convey", pid, t, arrive))
        start = max(arrive, placer_free)
        cyc = arm.place(placed[pid], start)
        cycles.append(cyc)
        ev.append(Event("placer", "place", pid, start, cyc.t1))
        placer_free = cyc.t1
        busy_q += cyc.t1 - start
        takes.append(start)
    end = max(placer_free, keys[-1].t)
    return JibRun(end, ev, keys, cycles, keys[-1].t - wait, busy_q, wait, jib.far, no_slot)


def simulate_single(res, truck, robot, pile: dict) -> JibRun:
    """단일 팔: 같은 팔·같은 머리로 더미에서 집고, 돌아서 팔을 낮춰 짐칸에 밀어 넣는다. 모든 동작이 차례로 진행된다."""
    from sero.planner.timing import Event
    from sero.planner.loader import Pose
    c = robot.cfg["jib"]
    jib = Jib(pile, c, pile_x0=c["mast"][0] - 0.7)
    placed = {p.parcel_id: p for p in res.placements}
    L, W, F = truck.L / 1000, truck.W / 1000, 0.78
    hi = c["beam_high"]
    keys = [Key(0.0, 0.0, 1.5, 1.9, None, hi, 0.0)]
    ev, cycles = [], []
    held = None

    def add(dt, **kw):
        k = keys[-1]
        d = {f: getattr(k, f) for f in ("th", "r", "y", "hold", "by", "tray")}
        d.update(kw)
        keys.append(Key(k.t + dt, **d))

    def hoist(y):
        add(abs(y - keys[-1].y) / c["hoist_mps"], y=y)

    def travel(p, by=None, **kw):
        a, b = (keys[-1].th, keys[-1].r), jib.polar(p)
        d = jib.swing(a, b)
        dz = abs((by if by is not None else keys[-1].by) - keys[-1].by) / c["mast_mps"]
        if d or dz:
            add(max(d, dz) + c["settle_s"], th=b[0], r=b[1], by=keys[-1].by if by is None else by, **kw)

    def grab(pid):
        top = jib.base[pid] + jib.h(pid)
        hoist(max(keys[-1].y, jib.clear_y()))
        travel(jib.pos[pid], by=hi)
        hoist(top)
        add(c["grab_s"], hold=pid)
        jib.in_pile.discard(pid)
        jib.buffer.discard(pid)
        hoist(jib.clear_y() + jib.h(pid))
        add(c["hook_s"], tray=1.0)                     # 공중에서 판을 밑으로

    def drop(pid, p, y):
        travel(p)
        hoist(y + jib.h(pid))
        add(c["release_s"], hold=None, tray=0.0)
        jib.pos[pid], jib.base[pid] = p, y

    for n, a in enumerate(res.actions):
        pid, t0 = a.parcel_id, keys[-1].t
        if a.kind == "scan":
            s = c["scan_s"]
            add(s * .25, th=-1.2, r=2.5)
            add(s * .5, th=1.2)
            add(s * .25, th=0.0)
            ev.append(Event("jib", "scan", None, t0, keys[-1].t))
            continue
        if a.kind == "reposition":
            continue
        if held != pid:
            grab(pid)
        held = None
        if a.kind == "read_label":
            add(c["inspect_s"])
            if n + 1 < len(res.actions) and res.actions[n + 1].parcel_id == pid:
                held = pid
            else:
                drop(pid, jib.pos[pid], jib.base[pid])
                jib.in_pile.add(pid)
            ev.append(Event("jib", "read_label", pid, t0, keys[-1].t))
            continue
        if a.kind in ("relocate", "reject"):
            p = jib.slot(pid, jib.pos[pid])
            if p is None:
                jib_no = getattr(jib, "no_slot", 0) + 1
                jib.no_slot = jib_no
                p = jib.pos[pid]
            drop(pid, p, 0.0)
            jib.buffer.add(pid)
            ev.append(Event("jib", a.kind, pid, t0, keys[-1].t))
            continue
        # ── 짐칸에 싣기 ──
        q = placed[pid]
        zb = F + q.z / 1000                              # 택배 밑면 높이 (땅 기준)
        back = (L - q.x1 / 1000, (q.y + q.dy / 2) / 1000 - W / 2)   # 머리 뒤판이 설 곳 = 택배 문 쪽 면
        door = (-0.15, back[1] * 0.3)
        hoist(jib.clear_y() + jib.h(pid))
        # 돌면서 팔을 천장 아래로 낮춘다. 위 흡착판은 접고, 막대는 머리 뒤판(택배 밑면 + 0.15m)에 연결
        travel(door, by=zb + c["beam_head_drop"], y=zb + 0.17)
        t_in = keys[-1].t
        b = jib.polar(back)
        add(abs(b[1] - keys[-1].r) / c["inside_mps"] + abs(b[0] - keys[-1].th) / c["slew_rad_s"] + c["settle_s"], th=b[0], r=b[1])
        add(0.3, y=zb + 0.15)
        add(q.dx / 1000 / c["unload_mps"] + c["settle_s"], hold=None, tray=0.0)   # 판 빼며 내려놓기
        jib.in_pile.discard(pid)
        jib.buffer.discard(pid)
        d = jib.polar(door)
        add(abs(d[1] - keys[-1].r) / c["inside_mps"] + c["settle_s"], th=d[0], r=d[1], y=zb + 0.2)
        ev.append(Event("jib", "pick", pid, t0, t_in))
        ev.append(Event("jib", "place", pid, t_in, keys[-1].t))
        cycles.append(type("Cyc", (), {"parcel_id": pid, "t0": t_in, "t1": keys[-1].t, "phases": []})())
        add(abs(hi - keys[-1].by) / c["mast_mps"], by=hi)            # 팔을 다시 높이
    total = keys[-1].t
    run = JibRun(total, ev, keys, cycles, total, total, 0.0, jib.far, getattr(jib, "no_slot", 0))
    return run
