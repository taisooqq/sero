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
