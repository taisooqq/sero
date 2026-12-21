"""P0 플래너 실행: 합성 루트·택배·더미 → 적재 계획 → 검증 → 결과 파일.

    uv run sero-p0 --stops 40 --seed 0
    uv run python -m sero.cli --stops 60 --foreign 2 --missing 1 --set window_size=3
"""
from __future__ import annotations

import argparse
import json
import sys
from dataclasses import asdict
from pathlib import Path

import yaml

from sero.core.models import TruckSpec
from sero.core.rules import DEFAULT_RULES, DEFAULT_TRUCK, LoadingRules
from sero.data.generator import generate_parcels, generate_route, make_pile
from sero.planner.session import LoadingSession
from sero.planner.timing import RobotModel, simulate
from sero.planner.verify import verify

METRIC_LABELS = {
    "parcels_total": "루트 택배 수", "loaded": "적재", "unplaced": "미적재",
    "volume_m3": "적재 부피(m³)", "fill_ratio": "부피 채움률", "stack_density": "쌓인 부분 밀도", "reachable_fill": "팔 닿는 부피 채움률", "weight_kg": "적재 무게(kg)",
    "blocking_max": "가림 최대(개)", "blocking_avg": "가림 평균(개)", "relocations": "헤집기(빼 두기) 횟수",
    "label_reads": "송장 들어 읽기", "human_interventions": "사람 개입 요청", "est_minutes": "예상 소요(분)",
    "parcels_per_hour": "시간당 적재 개수",
}


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description="sero P0 적재 플래너")
    ap.add_argument("--stops", type=int, default=40, help="정류지 수")
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--foreign", type=int, default=0, help="목록에 없는 택배 수 (예외 시험)")
    ap.add_argument("--missing", type=int, default=0, help="더미에서 빠진 택배 수 (예외 시험)")
    ap.add_argument("--rules", default=str(DEFAULT_RULES))
    ap.add_argument("--truck", default=str(DEFAULT_TRUCK))
    ap.add_argument("--set", action="append", default=[], metavar="KEY=VALUE", help="규칙 값 덮어쓰기 (여러 번 가능)")
    ap.add_argument("--out", default="outputs/p0", help="결과 폴더")
    ap.add_argument("--robot", choices=["crane", "boom", "allinone", "single"], help="로봇 모델 (기본: rules/loading.yaml의 robot)")
    ap.add_argument("--pickers", type=int, choices=range(1, 5), default=1, help="집기 전용 로봇 수 (boom)")
    ap.add_argument("--search", choices=["oracle", "blind", "camera", "belief"], help="더미에서 찾는 방법")
    ap.add_argument("--search-view", action="store_true", help="더미에서 찾는 과정 화면(2D)도 만들기 (boom)")
    ap.add_argument("--no-viz", action="store_true")
    a = ap.parse_args(argv)

    overrides = {k: yaml.safe_load(v) for k, v in (s.split("=", 1) for s in a.set)}
    if a.robot:
        overrides["robot"] = a.robot
    if a.search:
        base = yaml.safe_load(Path(a.rules).read_text(encoding="utf-8")).get("search") or {}
        overrides["search"] = {**base, "policy": a.search}
    rules = LoadingRules.load(a.rules, **overrides)
    truck = TruckSpec.load(a.truck)
    route = generate_route(a.stops, seed=a.seed)
    parcels = generate_parcels(route, seed=a.seed, n_foreign=a.foreign)
    pile, missing = make_pile(parcels, seed=a.seed, missing=a.missing)

    res = LoadingSession(truck, rules, route, parcels, pile).run()
    if a.pickers > 1:
        if rules.robot != "boom":
            ap.error("--pickers는 --robot boom에서만 쓸 수 있습니다")
        res.timeline = simulate(res, truck, RobotModel.load(rules.robot), pile, a.pickers)
        res.est_time_s = res.timeline.total_s
    rep = verify(res, truck, rules, parcels)
    if rules.robot == "allinone":
        tl = res.timeline
        if tl.out_of_reach:
            print(f"타워팔이 안 닿는 택배 {len(tl.out_of_reach)}개: 사람이 로봇 쪽으로 밀어 줘야 함")
        if tl.no_slot:
            print(f"옆에 치울 바닥이 모자란 횟수 {tl.no_slot}번: 사람이 받아 두거나 더미를 나눠야 함")

    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    plan = {
        "truck": asdict(truck), "route": [asdict(s) for s in route.stops],
        "parcels": [asdict(p) for p in parcels],
        "placements": [asdict(c) for c in sorted(res.placements, key=lambda c: c.load_index)],
        "actions": [asdict(x) for x in res.actions],
        "exceptions": [{**asdict(e), "message": e.message()} for e in res.exceptions],
        "metrics": rep.metrics, "errors": rep.errors,
    }
    (out / "plan.json").write_text(json.dumps(plan, ensure_ascii=False, indent=1), encoding="utf-8", newline="\n")

    print(f"트럭 {truck.name}  루트 {route.id}  정류지 {len(route.stops)}곳  그룹 {len(res.groups)}개")
    for k, v in rep.metrics.items():
        print(f"  {METRIC_LABELS.get(k, k):<14} {v}")
    if res.exceptions:
        print("예외 알림:")
        for e in res.exceptions:
            print(f"  - {e.message()}  {e.parcel_ids[:6]}{' …' if len(e.parcel_ids) > 6 else ''}")
    print("검증:", "통과" if rep.ok else f"실패 {len(rep.errors)}건")
    for e in rep.errors[:20]:
        print("  !", e)

    if not a.no_viz:
        from sero.viz.plot3d import render
        html = render(truck, res, {p.id: p for p in parcels}, rep.metrics)
        (out / "plan.html").write_text(html, encoding="utf-8", newline="\n")
        print("3D 결과:", (out / "plan.html").as_posix())
        if rules.robot in ("boom", "allinone", "single"):
            from sero.viz import loading3d, replay
            manifest = {p.id: p for p in parcels if p.stop_code}
            data = loading3d.build(truck, res, RobotModel.load(rules.robot), manifest, pile, rules)
            (out / "loading.html").write_text(loading3d.render(data), encoding="utf-8", newline="\n")
            print("적재 로봇 3D:", (out / "loading.html").as_posix())
            if a.search_view and rules.robot == "boom":
                data = replay.build(truck, res, res.timeline, pile, rules, manifest)
                (out / "search.html").write_text(replay.render(data), encoding="utf-8", newline="\n")
                print("찾기 화면(2D):", (out / "search.html").as_posix())
    print("계획 파일:", (out / "plan.json").as_posix())
    return 0 if rep.ok else 1


if __name__ == "__main__":
    sys.exit(main())
