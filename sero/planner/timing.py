"""로봇 동작 시간 모델: 같은 적재 계획(동작 목록)을 로봇 구조별로 시간표로 바꾼다.

- sequential (A 크레인형): 한 팔이 집기 → 놓기 → 돌아오기를 차례로 한다.
- integrated (일체형): 한 몸체의 뒤쪽 타워팔이 집는 동안 앞쪽 배치기가 놓는다 (jib.py).
- pipeline  (B' 붐형): 집는 로봇이 벨트에 올리는 동안 붐 끝 배치기가 앞 택배를 놓는다.
  벨트 위 택배 수(capacity)가 차면 집는 팔이 기다린다.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from pathlib import Path

import yaml

from sero.core.models import TruckSpec
from sero.core.rules import ROOT
from sero.planner.layout import ENTRY_X, Site
from sero.planner.loader import LoaderArm

ROBOTS_DIR = ROOT / "rules" / "robots"


@dataclass
class RobotModel:
    name: str
    kind: str
    reach: list
    cfg: dict

    @classmethod
    def load(cls, name: str) -> "RobotModel":
        d = yaml.safe_load((ROBOTS_DIR / f"{name}.yaml").read_text(encoding="utf-8"))
        return cls(d["name"], d["kind"], d["reach_height_by_depth_mm"], d)


@dataclass
class Event:
    who: str          # picker1.. / belt / placer / robot
    kind: str         # pick / relocate / read_label / reject / side_place / place / reposition / convey
    parcel_id: str | None
    t0: float
    t1: float
    info: dict = field(default_factory=dict)


@dataclass
class Timeline:
    robot: str
    total_s: float
    events: list[Event]
    picker_busy_s: float = 0.0
    placer_busy_s: float = 0.0
    wait_s: float = 0.0       # 벨트가 꽉 차 집는 로봇이 기다린 시간
    driven_m: float = 0.0     # 집는 로봇 이동 거리


def simulate(res, truck: TruckSpec, robot: RobotModel, pile: dict, n_pickers: int | None = None) -> Timeline:
    if robot.kind == "sequential":
        return _sequential(res, robot)
    if robot.kind == "single":
        from sero.planner.jib import simulate_single
        return simulate_single(res, truck, robot, pile)
    if robot.kind == "integrated":
        from sero.planner.jib import simulate_integrated
        return simulate_integrated(res, truck, robot, pile)
    return _pipeline(res, truck, robot, pile, n_pickers)


def _sequential(res, robot: RobotModel) -> Timeline:
    t, ev = 0.0, []
    T = robot.cfg["timing_s"]
    dur = {"place": T["pick_place"], "relocate": T["relocate"], "reject": T["relocate"],
           "read_label": T["read_label"], "reposition": T["side_reposition"], "scan": T["scan"]}
    for a in res.actions:
        d = dur[a.kind]
        ev.append(Event("robot", a.kind, a.parcel_id, t, t + d))
        t += d
    return Timeline(robot.name, t, ev, picker_busy_s=t, placer_busy_s=t)


def _plen(pts) -> float:
    return sum(math.dist(a, b) for a, b in zip(pts, pts[1:]))


@dataclass
class _Picker:
    s: float                        # 더미 둘레 길 위의 위치
    here: tuple                     # 실제로 선 점
    t: float = 0.0                  # 일이 끝나는 시각
    busy: float = 0.0


def _pipeline(res, truck: TruckSpec, robot: RobotModel, pile: dict, n_pickers: int | None = None) -> Timeline:
    """집기 전용 로봇 n대 + 적재 전용(붐 + 끝 배치기) 1대.

    여러 대일 때 지키는 것: ① 덮은 택배를 다 치운 뒤에 집기 ② 송장 확인이 끝나야 그 뒤 일을 정함
    ③ 벨트에는 계획한 순서대로 한 번에 하나씩 올림. 로봇끼리 길을 비키는 시간은 넣지 않았다 (낙관적인 값).
    """
    c = robot.cfg
    pk, belt, pl = c["picker"], c["belt"], c["placer"]
    placed = {p.parcel_id: p for p in res.placements}
    L, W = truck.L / 1000, truck.W / 1000
    site = Site(pile, truck)
    reach, v = pk["arm_reach_m"], pk["drive_mps"]
    loc = {pid: site.pile_pos(pid) for pid in pile}     # 택배의 지금 위치 (X, Z)
    slot_of: dict[str, tuple] = {}
    s0, p0 = site.stand((ENTRY_X, 0.0), math.dist(*site.corners[:2]) / 2, reach)
    bots = [_Picker(s0, p0) for _ in range(n_pickers or pk.get("count", 1))]
    gone: dict[str, float] = {}     # 더미에서 빠진 시각
    done: dict[str, float] = {}     # 마지막 동작이 끝난 시각
    info_t = entry_free = placer_free = busy_q = wait = driven = 0.0
    takes: list[float] = []
    n_reject = 0
    arm = LoaderArm(truck, pl, c["access"]["corridor_mm"])
    ev: list[Event] = []
    held, bot = None, bots[0]       # 들어서 확인한 택배를 내려놓지 않고 이어서 옮길 때 같은 로봇이 계속

    def route_to(b: _Picker, target):
        if math.dist(b.here, target) <= reach:
            return [b.here], b.s, b.here
        s1, stop = site.stand(target, b.s, reach)
        return [b.here, *site.path(b.s, s1), stop], s1, stop

    def go(b: _Picker, target):
        nonlocal driven
        path, b.s, b.here = route_to(b, target)
        driven += _plen(path)
        return path, _plen(path) / v

    for n, a in enumerate(res.actions):
        pid = a.parcel_id
        if a.kind == "scan":
            d = site.perim / v / len(bots)      # 나눠서 촬영
            for i, b in enumerate(bots):
                ev.append(Event(f"picker{i + 1}", "scan", None, 0.0, d))
                b.t, b.busy = d, d
            driven += site.perim
            info_t = d
            continue
        if a.kind == "reposition":
            continue                # 붐 유닛은 뒷문에 고정, 옆문은 집는 로봇이 직접 다녀온다
        p = placed.get(pid)
        src = loc[pid]
        ready = max([info_t, done.get(pid, 0.0), *(gone.get(j, 0.0) for j in pile[pid].covered_by)])
        if held != pid:             # 가장 먼저 집을 수 있는 로봇이 맡음
            bot = min(bots, key=lambda b: (max(b.t, ready) + _plen(route_to(b, src)[0]) / v, b.t))
        t0 = bot.t if held == pid else max(bot.t, ready)
        path1, t1 = go(bot, src)
        grab = 0.0 if held == pid else t1 + pk["swing_s"] + pk["grab_s"]
        held = None
        info = {"src": src, "path_src": path1}
        if a.kind == "read_label":
            kind, dest, path2, carry = "read_label", src, [path1[-1]], 0.0
            dur = grab + pk["inspect_s"]
            info_t = t0 + dur
            if n + 1 < len(res.actions) and res.actions[n + 1].parcel_id == pid:
                held = pid
            else:
                dur += pk["release_s"]
        elif a.kind == "place" and p.door == "side":
            kind = "side_place"
            dest = (L - (p.x + p.dx / 2) / 1000, (p.y + p.dy / 2) / 1000 - W / 2)
            gate_s, door = math.dist(*site.corners[:2]), (0.0, W / 2 + 0.9)   # 옆문 쪽 모퉁이
            path2 = [bot.here, *site.path(bot.s, gate_s), door, (dest[0], door[1])]
            back = [path2[-1], door, site.at(gate_s)]
            carry = _plen(path2) / v
            driven += _plen(path2) + _plen(back)
            bot.s, bot.here = gate_s, site.at(gate_s)
            info.update(path_back=back, back_s=_plen(back) / v)
            dur = grab + carry + pk["swing_s"] + pk["release_s"] + _plen(back) / v
        else:
            if pid in slot_of:
                site.free.append(slot_of.pop(pid))
            if a.kind == "place":
                kind, dest = "pick", (ENTRY_X, 0.0)
            elif a.kind == "relocate":
                kind = "relocate"
                dest = min((q for q in site.free if q != src), key=lambda q: math.dist(q, bot.here))
                site.free.remove(dest)
                slot_of[pid] = dest
            else:
                kind, dest = "reject", site.reject[n_reject]
                n_reject += 1
            path2, carry = go(bot, dest)
            dur = grab + carry + pk["swing_s"] + pk["release_s"]
        t_end = t0 + dur
        if kind == "pick":          # 벨트가 꽉 찼거나 앞 순서 택배가 아직이면 올려놓기 직전에 기다린다
            gate = entry_free
            if len(takes) >= belt["capacity"]:
                gate = max(gate, takes[len(takes) - belt["capacity"]])
            w = max(0.0, gate - (t_end - pk["release_s"]))
            wait += w
            t_end += w
            entry_free = t_end
        if kind != "read_label" or held:
            gone[pid] = min(gone.get(pid, math.inf), t0 + grab)
        info.update(dest=dest, path_dst=path2, grab_s=grab, carry_s=carry)
        ev.append(Event(f"picker{bots.index(bot) + 1}", kind, pid, t0, t_end, info))
        bot.t = t_end
        bot.busy += dur
        done[pid] = t_end
        if held != pid:
            loc[pid] = dest
        if kind != "pick":
            continue
        arrive = t_end + max(0.2, arm.pose.cart - ENTRY_X) / belt["speed_mps"]
        ev.append(Event("belt", "convey", pid, t_end, arrive, {"tip_x": arm.pose.cart}))
        start = max(arrive, placer_free)
        cyc = arm.place(p, start)
        ev.append(Event("placer", "place", pid, start, cyc.t1))
        placer_free = cyc.t1
        busy_q += cyc.t1 - start
        takes.append(start)
    total = max(placer_free, *(b.t for b in bots))
    return Timeline(robot.name, total, ev, sum(b.busy for b in bots) / len(bots), busy_q, wait, driven)
