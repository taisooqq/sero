import pytest

from sero.core.models import Placement, TruckSpec
from sero.core.rules import DEFAULT_TRUCK, LoadingRules
from sero.data.generator import generate_parcels, generate_route, make_pile
from sero.planner.blocking import blocks
from sero.planner.session import LoadingSession, build_groups
from sero.planner.verify import blocking_counts, verify

TRUCK = TruckSpec.load(DEFAULT_TRUCK)


def run(seed=0, stops=40, foreign=0, missing=0, **rules):
    r = LoadingRules.load(**rules)
    route = generate_route(stops, seed=seed)
    ps = generate_parcels(route, seed=seed, n_foreign=foreign)
    pile, miss = make_pile(ps, seed=seed, missing=missing)
    res = LoadingSession(TRUCK, r, route, ps, pile).run()
    return res, verify(res, TRUCK, r, ps), r, ps, miss


@pytest.mark.parametrize("seed", range(4))
def test_plan_passes_independent_verifier(seed):
    res, rep, *_ = run(seed)
    assert rep.ok, rep.errors[:5]


@pytest.mark.parametrize("seed", range(4))
def test_planner_quality_baseline(seed):
    """품질 지표 (정확성 아님): 로봇 팔 높이 한계를 빼고 본 플래너 자체 실력. P0 기준선 90% 이상."""
    res, rep, *_ = run(seed, robot_reach={"enabled": False})
    assert rep.metrics["loaded"] >= 0.90 * rep.metrics["parcels_total"]


def test_last_stop_is_innermost():
    """핵심 규칙: 마지막 권역(D) 택배가 짐칸 안쪽, 첫 권역(A)이 문 쪽."""
    res, rep, *_ = run(1)
    rear = [c for c in res.placements if c.door == "rear"]
    mean_x = {z: sum(c.x for c in rear if c.zone == z) / max(1, sum(c.zone == z for c in rear)) for z in "ABCD"}
    assert mean_x["D"] < mean_x["C"] < mean_x["B"] < mean_x["A"]


def test_zone_never_blocks_earlier_zone():
    res, *_ = run(2)
    pl = res.placements
    for p in pl:
        for q in pl:
            if q.door == p.door and q.zone > p.zone and blocks(q, p):
                pytest.fail(f"{q.zone} {q.parcel_id} blocks {p.zone} {p.parcel_id}")


def test_blocking_limit_respected():
    res, rep, r, *_ = run(3, max_blocking=1)
    assert rep.ok, rep.errors[:5]
    assert max(blocking_counts(res.placements).values()) <= 1


def test_side_zone_only_small():
    res, rep, r, ps, _ = run(0)
    side = [c for c in res.placements if c.door == "side"]
    assert side, "옆문 구역이 비어 있음"
    assert all(c.y >= TRUCK.side_y0 and c.x1 <= TRUCK.side_x1 for c in side)


def test_exceptions_for_foreign_and_missing():
    res, rep, r, ps, miss = run(0, foreign=2, missing=1)
    kinds = {e.kind for e in res.exceptions}
    assert {"foreign_parcel", "missing"} <= kinds
    assert not any(c.parcel_id.startswith("X") for c in res.placements)
    assert miss[0] in next(e for e in res.exceptions if e.kind == "missing").parcel_ids
    for e in res.exceptions:
        assert e.what and e.where and e.action  # [무슨 일 / 어디 / 해 줄 일]


def test_same_building_grouped():
    route = generate_route(40, seed=0, same_building_p=1.0)
    groups = build_groups(route, True)
    assert len(groups) == 4  # 권역마다 한 건물


def test_blocks_geometry():
    def pl(x, y, z, rank):
        return Placement("p", x, y, z, 100, 100, 100, "rear", 0, rank, "A", "s")
    inner = pl(0, 0, 0, 1)
    assert blocks(pl(100, 0, 0, 2), inner)       # 문 쪽 앞
    assert blocks(pl(0, 0, 100, 2), inner)       # 위
    assert not blocks(pl(0, 100, 0, 2), inner)   # 옆


def test_deterministic():
    a, *_ = run(1, foreign=2, missing=1)
    b, *_ = run(1, foreign=2, missing=1)
    assert [(c.parcel_id, c.x, c.y, c.z) for c in a.placements] == [(c.parcel_id, c.x, c.y, c.z) for c in b.placements]


def test_robot_reach_limit():
    """로봇 팔이 닿는 높이(깊이별)를 넘겨 쌓지 않는다."""
    res, rep, r, *_ = run(0)
    assert rep.ok, rep.errors[:5]
    for c in res.placements:
        if c.door == "rear":
            assert c.z1 <= r.robot_reach.limit(c.x) + 1


# ── 찾기 · 집기/적재 분리 ──
def test_camera_never_reads_covered_label():
    from sero.planner.perception import PileCamera
    r = LoadingRules.load()
    pile, _ = make_pile(generate_parcels(generate_route(40, seed=0), seed=0), seed=0)
    cam = PileCamera(pile, r.search)
    got = cam.labels(set(pile), set(pile))
    assert got and all(pile[i].label_up and not (cam.occluders[i] & set(pile)) for i in got)
    assert len(got) < len(pile) * 0.75      # 덮인 택배는 모른다


def test_only_known_parcels_are_placed_and_missing_is_reported():
    res, rep, r, ps, miss = run(1, stops=20, missing=2)
    assert rep.ok, rep.errors[:5]
    assert set(miss) <= set(res.unplaced)
    assert any(e.kind == "missing" and set(e.parcel_ids) == set(miss) for e in res.exceptions)


def test_boom_access_rules_hold_and_second_picker_helps():
    from sero.planner.timing import RobotModel, simulate
    r = LoadingRules.load(robot="boom")
    route = generate_route(20, seed=0)
    ps = generate_parcels(route, seed=0)
    pile, _ = make_pile(ps, seed=0)
    res = LoadingSession(TRUCK, r, route, ps, pile).run()
    rep = verify(res, TRUCK, r, ps)
    assert rep.ok, rep.errors[:5]
    one, two = (simulate(res, TRUCK, RobotModel.load("boom"), pile, k) for k in (1, 2))
    assert two.total_s < one.total_s
    for tl in (one, two):                   # 벨트에는 계획 순서대로, 한 번에 하나씩
        picks = [e for e in tl.events if e.kind == "pick"]
        assert [e.parcel_id for e in picks] == [a.parcel_id for a in res.actions if a.kind == "place" and
                                                next(p for p in res.placements if p.parcel_id == a.parcel_id).door == "rear"]
        assert all(a.t1 <= b.t1 for a, b in zip(picks, picks[1:]))
        for who in {e.who for e in tl.events if e.who.startswith("picker")}:   # 한 로봇은 한 번에 한 일만
            evs = [e for e in tl.events if e.who == who]
            assert all(a.t1 <= b.t0 + 1e-6 for a, b in zip(evs, evs[1:]))


def _swept_hits(placements, cycles):
    """계획 코드와 따로, 배치기(판·택배·슬라이드·수레)가 지나가는 상자 모양 공간이 쌓인 택배와 겹치는지 센다 (m)."""
    from sero.planner.loader import TRAY
    L, W, hits = TRUCK.L / 1000, TRUCK.W / 1000, 0
    for i, (p, c) in enumerate(zip(placements, cycles)):
        pose = {n: o for n, _, o in c.phases}
        back, stop = pose["올리기"].cart, pose["앞으로 넣기"].cart
        tip = stop + TRAY + pose["앞으로 넣기"].ext
        assert tip == pytest.approx(L - p.x / 1000)          # 판 끝이 정확히 놓을 자리까지
        z0, z1 = p.y / 1000 - W / 2, p.y1 / 1000 - W / 2
        vols = [(back, back + TRAY, min(z0, -.35), max(z1, .35), p.z / 1000), (back, tip, z0, z1, p.z / 1000),
                (back - .05, stop + .05, min(z0, -.35), max(z1, .35), p.z / 1000), (-1, stop, -.33, .33, 0)]
        hits += any(min(b, L - q.x / 1000) - max(a, L - q.x1 / 1000) > .011 and q.z1 / 1000 - low > .011
                    and min(e, q.y1 / 1000 - W / 2) - max(d, q.y / 1000 - W / 2) > .011
                    for a, b, d, e, low in vols for q in placements[:i])
    return hits


def test_loader_never_sweeps_through_stacked_parcels():
    from sero.planner.loader import load_only
    from sero.planner.timing import RobotModel
    res, rep, *_ = run(1, stops=20, robot="boom")
    assert rep.ok, rep.errors[:5]
    rear = sorted((p for p in res.placements if p.door == "rear"), key=lambda p: p.load_index)
    cycles = load_only(res, TRUCK, RobotModel.load("boom"))
    assert len(cycles) == len(rear)
    assert _swept_hits(rear, cycles) == 0
    assert _swept_hits(rear[::-1], cycles[::-1]) > 0         # 검사가 실제로 걸러 내는지 (거꾸로 쌓으면 부딪힘)


def test_one_body_robot_picks_and_loads_in_plan_order():
    """일체형: 타워팔이 벨트에 올린 순서 = 적재 순서, 배치기는 택배가 도착한 뒤에만 받는다."""
    res, rep, r, ps, _ = run(2, stops=20, robot="allinone")
    assert rep.ok, rep.errors[:5]
    assert not any(c.door == "side" for c in res.placements)     # 뒷문에서만 싣는다
    tl = res.timeline
    assert not tl.out_of_reach and not tl.no_slot
    picks = [e.parcel_id for e in tl.events if e.kind == "pick"]
    assert picks == [c.parcel_id for c in sorted(res.placements, key=lambda c: c.load_index)]
    arrive = {e.parcel_id: e.t1 for e in tl.events if e.kind == "convey"}
    assert all(c.t0 >= arrive[c.parcel_id] - 1e-9 for c in tl.cycles)
    assert all(a.t1 <= b.t0 + 1e-9 for a, b in zip(tl.cycles, tl.cycles[1:]))
    keys = tl.keys                                                # 타워팔: 시간이 거꾸로 가지 않고, 손이 닿는 범위 안
    assert all(a.t <= b.t for a, b in zip(keys, keys[1:]))
    assert all(k.r <= 4.2 + 1e-9 for k in keys)


def test_single_arm_picks_and_loads_one_by_one_under_ceiling():
    """단일 팔: 같은 팔이 집기·싣기를 차례로 하고, 택배 밑면은 팔이 천장 아래로 들어갈 수 있는 높이까지만."""
    res, rep, r, ps, _ = run(2, stops=20, robot="single")
    assert rep.ok, rep.errors[:5]
    assert not any(c.door == "side" for c in res.placements)
    assert all(c.z <= r.access.max_base_mm for c in res.placements)
    tl = res.timeline
    assert not tl.out_of_reach and not tl.no_slot
    places = [e.parcel_id for e in tl.events if e.kind == "place"]
    assert places == [c.parcel_id for c in sorted(res.placements, key=lambda c: c.load_index)]
    ev = sorted((e for e in tl.events if e.who == "jib"), key=lambda e: e.t0)   # 팔이 하나 → 동작이 겹치지 않는다
    assert all(a.t1 <= b.t0 + 1e-9 for a, b in zip(ev, ev[1:]))
    keys = tl.keys
    assert all(a.t <= b.t for a, b in zip(keys, keys[1:]))
    assert all(k.r <= 4.4 + 1e-9 for k in keys)
