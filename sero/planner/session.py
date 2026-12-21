"""적재 세션: 더미에서 "다음에 무엇을 집을까"를 정하고, 집어 든 순간 "어디에 놓을까"를 정한다.

흐름 (docs/architecture.md 2-10)
  1) 옆문 단계: 소형 물량(송장 크기 등급 기준)을 옆문 구역에 먼저 싣는다. (실제 크기가 안 맞으면 뒷문 단계로)
  2) 뒷문 단계: 나중 배송 그룹부터(맨 안쪽부터). 허용 창 안의 그룹이면 순서 자유, 창은 권역을 넘지 않는다.
  다음 박스 고르기: 가린 것 없음 + 송장 읽힘인 후보 중 점수 최고. 없으면 가려진 송장 읽기 → 헤집기(옆 바닥에 빼 두기).
"""
from __future__ import annotations

import math

import numpy as np
from dataclasses import dataclass, field

from sero.core.models import ExceptionEvent, Parcel, Placement, Route, TruckSpec
from sero.core.rules import LoadingRules
from sero.data.generator import PileItem
from sero.planner.blocking import BlockingTracker
from sero.planner.perception import PileCamera
from sero.planner.placer import Placer
from sero.planner.timing import RobotModel, simulate

ROBOT_XY = (1.5, -0.4)  # 더미 기준 로봇 위치 (m) — 더미와 트럭 뒷문 사이


@dataclass
class Group:
    rank: int            # 배송 순번 (1 = 첫 배송)
    zone: str
    stop_codes: tuple[str, ...]
    building: str


@dataclass
class Action:
    kind: str            # place / relocate / read_label / reject / reposition
    parcel_id: str | None
    note: str = ""


@dataclass
class PlanResult:
    placements: list[Placement]
    actions: list[Action]
    exceptions: list[ExceptionEvent]
    groups: list[Group]
    unplaced: list[str]
    est_time_s: float
    counts: dict[str, int] = field(default_factory=dict)
    timeline: object = None   # sero.planner.timing.Timeline


def build_groups(route: Route, same_building: bool) -> list[Group]:
    groups: list[Group] = []
    for s in sorted(route.stops, key=lambda s: s.seq):
        g = groups[-1] if groups else None
        if same_building and g and g.building == s.building and g.zone == s.zone:
            g.stop_codes = g.stop_codes + (s.code,)
        else:
            groups.append(Group(len(groups) + 1, s.zone, (s.code,), s.building))
    return groups


def is_small(p: Parcel, rules: LoadingRules) -> bool:
    sz = rules.side_zone
    return max(p.dims.l, p.dims.w, p.dims.h) <= sz.small_max_dim_mm and p.dims.volume_l <= sz.small_max_volume_l


class LoadingSession:
    def __init__(self, truck: TruckSpec, rules: LoadingRules, route: Route, manifest: list[Parcel],
                 pile: dict[str, PileItem]):
        self.t, self.r, self.route = truck, rules, route
        self.manifest = {p.id: p for p in manifest if p.stop_code}
        self.pile = pile
        self.groups = build_groups(route, rules.group_same_building)
        self.group_of_stop = {c: g for g in self.groups for c in g.stop_codes}
        self.tracker = BlockingTracker(rules.max_blocking)
        self.rear = Placer(truck, rules, "rear", self.tracker)
        self.side = Placer(truck, rules, "side", self.tracker) if rules.side_zone.enabled else None
        self.in_pile = set(pile)              # 아직 더미에 있는 택배
        self.buffer: set[str] = set()         # 옆 바닥에 빼 둔 택배
        self.oracle = rules.search.policy == "oracle"
        self.known: set[str] = {i for i, it in pile.items() if it.label_up} if self.oracle else set()
        self.cam = PileCamera(pile, rules.search)
        self.side_todo: set[str] = set()      # 옆문 구역에 넣을 소형 (발견하는 대로)
        self.robot = RobotModel.load(rules.robot)
        self.rejected: set[str] = set()
        self.placed: dict[str, Placement] = {}
        self.failed: set[str] = set()         # 놓을 자리를 못 찾은 택배 (창이 움직이면 재시도)
        self.actions: list[Action] = []
        self.exceptions: list[ExceptionEvent] = []
        self.load_index = 0
        self._proposal = None

    # ── 상태 ─────────────────────────────────────────────
    def available(self, pid: str) -> bool:
        """지금 바로 집을 수 있나 (위에 덮은 것이 없음)."""
        if pid in self.buffer:
            return True
        return pid in self.in_pile and not (self.pile[pid].covered_by & self.in_pile)

    def _take(self, pid: str) -> None:
        self.in_pile.discard(pid)
        self.buffer.discard(pid)

    def _dist(self, pid: str) -> float:
        it = self.pile[pid]
        return math.hypot(it.x - ROBOT_XY[0], it.y - ROBOT_XY[1])

    # ── 기본 동작 ─────────────────────────────────────────
    def _read_label(self, pid: str) -> None:
        self.known.add(pid)
        self.actions.append(Action("read_label", pid))
        self._check_foreign(pid)

    def _check_foreign(self, pid: str) -> None:
        if pid not in self.manifest and pid not in self.rejected:
            self.rejected.add(pid)
            self.exceptions.append(ExceptionEvent(
                "request", "foreign_parcel", "목록에 없는 택배", f"택배 더미 ({pid})",
                "다른 루트 택배인지 확인 후 가져가 주세요 (로봇이 옆 바닥에 따로 둠)", [pid]))
            if pid in self.in_pile and self.available(pid):
                self._take(pid)
                self.actions.append(Action("reject", pid, "목록 외 택배 분리"))

    def _relocate(self, pid: str) -> None:
        """더미 위 택배를 옆 바닥(임시 자리)으로 빼 둔다. 드는 김에 송장도 읽는다."""
        self.in_pile.discard(pid)
        self.known.add(pid)
        if pid in self.manifest:
            self.buffer.add(pid)
            self.actions.append(Action("relocate", pid))
        else:
            self._check_foreign(pid)
            self.actions.append(Action("reject", pid, "목록 외 택배 분리"))

    def _dig_for(self, pid: str) -> None:
        """pid를 덮은 택배들을 위에서부터 치운다."""
        while True:
            covers = sorted(c for c in self.pile[pid].covered_by if c in self.in_pile)
            if not covers:
                return
            top = next(c for c in covers if not (self.pile[c].covered_by & self.in_pile)) \
                if any(not (self.pile[c].covered_by & self.in_pile) for c in covers) else None
            if top is None:  # 덮은 택배도 또 덮여 있음 → 그 위부터
                pid = covers[0]
                continue
            self._relocate(top)

    def _place(self, pid: str, region: str) -> Placement | None:
        p = self.manifest[pid]
        g = self.group_of_stop[p.stop_code]
        placer = self.side if region == "side" else self.rear
        o, self._proposal = self._proposal, None
        if o is not None and o.parcel.id == pid and o.placement.door == region:
            c = placer.commit(o)   # _best_fit에서 미리 찾은 자리
        else:
            c = placer.find(p, g.rank, g.zone, p.stop_code, self.load_index + 1)
        if c is None:
            return None
        self.load_index += 1
        self._take(pid)
        self.placed[pid] = c
        self.actions.append(Action("place", pid, f"{region} {g.zone} {p.stop_code}"))
        return c

    # ── 찾기 (카메라로 보이는 것만 안다) ────────────────────
    def _look(self) -> None:
        """카메라에 새로 보이는 송장을 기억한다."""
        if self.r.search.policy in ("camera", "belief"):
            for pid in self.cam.labels(self.in_pile - self.known, self.in_pile):
                self.known.add(pid)
                self._check_foreign(pid)

    def _search_step(self, cands: set[str]) -> bool:
        """바로 집을 후보가 없을 때 택배 하나를 들어 보거나 치운다. 더 할 일이 없으면 False."""
        self._look()
        if any(c in self.known and self.available(c) for c in cands):
            return True
        tops = sorted(i for i in self.in_pile if self.available(i))
        if not tops:
            return False
        located = sorted(c for c in cands if c in self.known and c in self.in_pile)
        unlocated = {i: p for i, p in self.manifest.items() if i not in self.known and i not in self.placed}
        if not located and not any(c in unlocated for c in cands):
            return False
        if self.r.search.policy == "belief":
            pick = self._most_promising(cands, tops, located, unlocated)
        elif located:      # 송장은 보이는데 일부가 덮임 → 덮은 것부터 치움
            pick = min((self._top_cover(c) for c in located), key=self._dist)
        else:              # 가까운 것부터. 송장을 모르는 것 먼저
            pick = min(tops, key=lambda i: (i in self.known, self._dist(i)))
        if pick not in self.known:
            self._read_label(pick)          # 들어서 확인
            if pick in cands or pick not in self.in_pile:
                return True
        self._relocate(pick)                # 필요한 게 아니면 든 김에 옆으로
        return True

    def _top_cover(self, pid: str) -> str:
        """pid를 덮은 것들 중 지금 바로 치울 수 있는 맨 위 택배."""
        while not self.available(pid):
            pid = min(self.pile[pid].covered_by & self.in_pile, key=lambda c: (self._n_cover(c), c))
        return pid

    def _n_cover(self, pid: str) -> int:
        return len(self.pile[pid].covered_by & self.in_pile)

    def _most_promising(self, cands, tops, located, unlocated) -> str:
        """들거나 치울 택배마다 '필요한 택배를 얻을 기대 개수 ÷ 드는 수고'를 계산해 가장 큰 것.
          ① 그 택배 자체가 필요한 것일 확률 (크기·종류 맞춰 보기)
          ② 치우면 드러날 공간에 필요한 택배가 숨어 있을 기대 개수
          ③ 이미 본 필요한 택배를 덮고 있으면, 남은 덮개 수만큼 나눈 값
        """
        unread = [i for i in tops if i not in self.known]
        seen = {i: self.cam.p_wanted(i, cands, unlocated) for i in unread}
        hidden_total = sum(self.cam.hidden_under(i) for i in tops) or 1.0
        n_hidden = max(0.0, sum(c in unlocated for c in cands) - sum(seen.values()))
        gain = {i: seen.get(i, 0.0) + n_hidden * self.cam.hidden_under(i) / hidden_total for i in tops}
        for c in located:
            gain[self._top_cover(c)] += 1.0 / self._n_cover(c)
        near = {i: self._dist(i) for i in tops}
        return max(tops, key=lambda i: (gain[i] / (9.0 + near[i]), i))   # 9초 = 들고 내리는 시간, 1m ≈ 1초

    def _side_opportunity(self) -> None:
        """집는 로봇이 옆문에 직접 넣을 수 있는 구조(붐형): 소형이 보이면 그때그때 옆문 구역에."""
        for pid in sorted(self.side_todo):
            if pid in self.known and self.available(pid):
                self.side_todo.discard(pid)
                if not is_small(self.manifest[pid], self.r) or self._place(pid, "side") is None:
                    self.back_to_rear.add(pid)

    # ── 다음 박스 고르기 ──────────────────────────────────
    def _best_fit(self, ranked: list[str], lag: dict[str, int], region: str) -> str:
        """점수 상위 K개를 미리 놓아 보고, 빈자리에 가장 잘 맞는 택배를 고른다.
        (위가 비어 보이는 택배는 카메라로 크기를 대략 안다는 전제)"""
        la = self.r.lookahead
        if la.k <= 1:
            return ranked[0]
        placer = self.side if region == "side" else self.rear
        best, best_cost = None, None
        for c in ranked[:la.k]:
            p = self.manifest[c]
            g = self.group_of_stop[p.stop_code]
            o = placer.propose(p, g.rank, g.zone, p.stop_code, self.load_index + 1)
            if o is None:
                continue
            band, fit = o.cost(la.band_mm)
            cost = (band, fit + la.lag_mm * lag[c])
            if best_cost is None or cost < best_cost:
                best, best_cost = c, cost
                self._proposal = o
        return best or ranked[0]

    def _choose(self, cands: set[str], lag: dict[str, int], region: str | None = None) -> str | None:
        """후보 중 하나를 '집을 수 있는 상태'로 만든 뒤 고른다. 없으면 None."""
        w = self.r.score
        while True:
            if not self.oracle:
                self._look()
            ready = sorted(c for c in cands if c in self.known and self.available(c))
            if ready:
                def score(c: str) -> float:
                    s = -w.group_lag * lag[c]
                    s += w.size * self.manifest[c].dims.volume_l if c in self.manifest else 0.0
                    if c in self.buffer:
                        s += w.from_buffer
                    else:
                        s -= w.distance * self._dist(c)
                    return s
                ranked = sorted(ready, key=score, reverse=True)
                return self._best_fit(ranked, lag, region) if region else ranked[0]
            if not self.oracle:
                if not self._search_step(cands):
                    return None
                continue
            # 위가 비었지만 송장이 안 보이는 택배 → 들어서 읽어 본다
            unread = sorted(i for i in self.in_pile if i not in self.known and self.available(i))
            if unread:
                self._read_label(min(unread, key=self._dist))
                continue
            # 후보가 모두 덮여 있음 → 덮은 게 가장 적은 후보를 파낸다
            buried = sorted(c for c in cands if c in self.in_pile)
            if not buried:
                return None
            target = min(buried, key=lambda c: (len(self.pile[c].covered_by & self.in_pile), lag[c]))
            self._dig_for(target)
            self.known.add(target)

    # ── 실행 ─────────────────────────────────────────────
    def run(self) -> PlanResult:
        self._capacity_check()
        if self.r.search.policy in ("camera", "belief"):
            self.actions.append(Action("scan", None, "더미를 한 바퀴 돌며 촬영"))
        side_ids = self._side_phase()
        self._rear_phase()
        return self._result(side_ids)

    def _capacity_check(self) -> None:
        """적재 시작 전에 "다 안 들어갈 것 같음"을 먼저 알린다. (송장 데이터의 부피 기준)"""
        t = self.t
        usable_l = (t.L - t.door_clearance) * t.W * t.max_stack_height / 1e6
        if self.r.robot_reach.enabled:  # 팔이 닿는 높이까지만
            xs = np.arange(0, t.L - t.door_clearance, 10)
            usable_l = float(np.minimum(self.r.robot_reach.limit(xs), t.max_stack_height).sum()) * 10 * t.W / 1e6
        expect_l = usable_l * self.r.capacity.expected_fill
        need_l = sum(p.dims.volume_l for p in self.manifest.values())
        if need_l > expect_l:
            self.exceptions.append(ExceptionEvent(
                "request", "over_capacity",
                f"용량 초과 예상 (택배 부피 {need_l / 1000:.1f}m³ > 예상 적재량 {expect_l / 1000:.1f}m³)",
                f"트럭 {t.name}",
                "관제: 첫 배송 쪽 일부를 다른 차량에 배정할지 정해 주세요 (로봇은 안쪽부터 계속 적재)"))

    def _side_phase(self) -> set[str]:
        if not self.side:
            return set()
        sz = self.r.side_zone
        cap = (self.t.side_x1 - self.t.side_x0) * self.t.side_depth * self.t.max_stack_height / 1e6 * sz.fill_factor
        # 송장 데이터의 크기 등급으로 후보 선정 (실제 크기는 집을 때 확인). 먼저 배송하는 것부터.
        small = sorted((p for p in self.manifest.values() if p.size_class in ("극소", "소") and (not self.oracle or p.id in self.pile)),
                       key=lambda p: self.group_of_stop[p.stop_code].rank)
        chosen, vol = set(), 0.0
        for p in small:
            est = p.dims.volume_l  # 데이터의 부피 등급 대신 근사 (P0)
            if vol + est > cap:
                break
            chosen.add(p.id)
            vol += est
        if not chosen:
            return set()
        if not self.oracle:
            if self.robot.kind == "pipeline":
                self.side_todo = chosen          # 뒷문 적재 중에 보이는 대로
                return chosen
            # 크레인형은 자리를 옮겨야 하므로, 처음에 바로 보이는 소형만 싣고 나머지는 뒷문으로
            self._look()
            chosen = {c for c in chosen if c in self.known and self.available(c)}
            if not chosen:
                return set()
        self.actions.append(Action("reposition", None, "옆문 앞으로 이동·고정"))
        lag = {c: 0 for c in chosen}
        todo = set(chosen)
        while todo:
            pid = self._choose(todo, lag)  # 옆문 구역은 소형만 → 고르기 단순
            if pid is None:
                break
            todo.discard(pid)
            if not is_small(self.manifest[pid], self.r) or self._place(pid, "side") is None:
                if pid in self.in_pile:      # 실제로는 소형이 아니거나 자리 없음 → 옆에 두고 뒷문 단계에서
                    self._relocate(pid)
        self.actions.append(Action("reposition", None, "뒷문 앞으로 이동·고정"))
        return chosen

    def _rear_phase(self) -> None:
        load_order = sorted(self.groups, key=lambda g: -g.rank)  # 마지막 배송 그룹부터
        pos = {g.rank: i for i, g in enumerate(load_order)}
        remaining: dict[int, set[str]] = {g.rank: set() for g in self.groups}
        for pid, p in self.manifest.items():
            if (not self.oracle or pid in self.pile) and pid not in self.placed and pid not in self.side_todo:
                remaining[self.group_of_stop[p.stop_code].rank].add(pid)
        fails: dict[str, int] = {}
        stuck: set[str] = set()      # 두 번 실패 → 이번 적재에서는 포기 (예외로 알림)
        last_ptr = None
        self.back_to_rear: set[str] = set()
        while True:
            self._look()
            self._side_opportunity()
            for pid in self.back_to_rear:
                remaining[self.group_of_stop[self.manifest[pid].stop_code].rank].add(pid)
            self.back_to_rear.clear()
            out = self.failed | stuck
            open_groups = [g for g in load_order if remaining[g.rank] - out]
            if not open_groups:
                if self.side_todo and self._choose(set(self.side_todo), {c: 0 for c in self.side_todo}):
                    continue        # 뒷문은 끝. 남은 소형을 찾아 옆문으로
                break
            ptr = open_groups[0]
            if last_ptr is not None and ptr is not last_ptr:
                self.failed.clear()          # 창이 움직이면 실패 택배를 한 번 더 시도
                out = stuck
                open_groups = [g for g in load_order if remaining[g.rank] - out]
                ptr = open_groups[0]
            last_ptr = ptr
            window = [g for g in open_groups
                      if g.zone == ptr.zone and pos[g.rank] - pos[ptr.rank] < self.r.window_size]
            lag = {c: pos[g.rank] - pos[ptr.rank] for g in window for c in remaining[g.rank] - out}
            pid = self._choose(set(lag), lag, "rear")
            if pid is None:
                if self.oracle:
                    break
                stuck |= set(lag)            # 더미를 다 뒤져도 없음 → 누락으로 알림
                continue
            rank = self.group_of_stop[self.manifest[pid].stop_code].rank
            if self._place(pid, "rear") is not None:
                remaining[rank].discard(pid)
                continue
            fails[pid] = fails.get(pid, 0) + 1
            (stuck if fails[pid] >= 2 else self.failed).add(pid)
            if pid in self.in_pile:
                self._relocate(pid)

    def _result(self, side_ids: set[str]) -> PlanResult:
        unplaced = sorted(set(self.manifest) - set(self.placed))
        missing = [i for i in unplaced if i not in self.pile]
        stuck = [i for i in unplaced if i in self.pile]
        if missing:
            self.exceptions.append(ExceptionEvent(
                "request", "missing", f"택배 {len(missing)}개가 더미에 없음", "택배 더미",
                "누락 택배를 찾아 더미에 놓아 주세요 (찾으면 이어서 적재)", missing))
        if stuck:
            self.exceptions.append(ExceptionEvent(
                "request", "no_space", f"택배 {len(stuck)}개 놓을 자리 없음", "옆 바닥 임시 자리",
                "기사님이 직접 실어 주세요 (규칙상 남은 자리가 없음)", stuck))
        counts = {k: sum(a.kind == k for a in self.actions) for k in ("place", "relocate", "read_label", "reject", "reposition", "scan")}
        res = PlanResult(list(self.placed.values()), self.actions, self.exceptions, self.groups, unplaced, 0.0, counts)
        # 같은 계획을 로봇 구조별 시간표로 (rules/robots/<robot>.yaml)
        res.timeline = simulate(res, self.t, self.robot, self.pile)
        res.est_time_s = res.timeline.total_s
        return res
