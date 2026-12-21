"""찾기 시뮬레이션 화면: 위에서 내려다본 더미 + 집기 로봇 + 짐칸을 시간 순서대로 재생 (물리 계산 아님, 계획 재생)."""
from __future__ import annotations

import json
import math
from pathlib import Path

from sero.core.models import TruckSpec
from sero.planner.layout import Site
from sero.planner.perception import PileCamera
from sero.planner.timing import Timeline

DO = {"scan": "더미 촬영", "read_label": "들어서 송장 확인", "relocate": "옆으로 치우기", "pick": "벨트로 옮기기",
      "side_place": "옆문에 싣기", "reject": "목록 외 택배 분리"}


def build(truck: TruckSpec, res, tl: Timeline, pile: dict, rules, manifest: dict) -> dict:
    site, cam = Site(pile, truck), PileCamera(pile, rules.search)
    work = [e for e in tl.events if e.who.startswith("picker") and e.parcel_id]
    placed = {c.parcel_id: c for c in res.placements}
    L, W = truck.L / 1000, truck.W / 1000
    gone, lift = {}, {}
    for e in work:
        g = e.t0 + e.info["grab_s"]
        lift.setdefault(e.parcel_id, g)
        if e.kind != "read_label":
            gone.setdefault(e.parcel_id, g)
    scan = max((e.t1 for e in tl.events if e.kind == "scan"), default=0.0)
    see = rules.search.policy in ("camera", "belief")
    items = []
    for pid, it in sorted(pile.items(), key=lambda q: q[1].base):
        t = lift.get(pid, 1e9)
        if see and pid in cam.readable:
            t = min(t, max([scan, *(gone.get(j, 1e9) for j in cam.occluders[pid])]))
        x, z = site.pile_pos(pid)
        d, c = it.parcel.dims, placed.get(pid)
        items.append({"id": pid, "x": x, "z": z, "sx": d.w / 1000, "sz": d.l / 1000, "top": round(it.top, 2), "known": round(t, 1),
                      "zone": manifest[pid].stop_code[3] if pid in manifest else "X", "stop": pid in manifest and manifest[pid].stop_code or "목록 외",
                      "moves": [], "end": [L - (c.x + c.dx / 2) / 1000, (c.y + c.dy / 2) / 1000 - W / 2, c.dx / 1000, c.dy / 1000, round(c.z1 / 1000, 2)] if c else None,
                      "endT": None})
    by = {i["id"]: i for i in items}
    bots: dict[str, list] = {}
    for e in tl.events:
        if e.who == "placer":
            by[e.parcel_id]["endT"] = round(e.t1, 1)
        if not e.who.startswith("picker"):
            continue
        track = bots.setdefault(e.who, [])
        i = e.info
        if e.kind == "scan":
            track.append({"t0": 0, "t1": e.t1, "do": DO["scan"], "id": None, "path": [[e.t1 * k / 40, *site.at(site.perim * k / 40)] for k in range(41)]})
            continue
        def timed(pts, a, b):
            s = [0.0]
            for p, q in zip(pts, pts[1:]):
                s.append(s[-1] + math.dist(p, q))
            return [[a + (b - a) * d / (s[-1] or 1), *q] for d, q in zip(s, pts)]   # 일정한 속도로
        tg = e.t0 + i["grab_s"]
        tc = tg + i["carry_s"]
        path = timed(i["path_src"], e.t0, max(e.t0, tg - 4.5)) + [[tg, *i["path_src"][-1]]] + timed(i["path_dst"], tg, tc)
        if "path_back" in i:
            path += timed(i["path_back"], e.t1 - i["back_s"], e.t1)
        track.append({"t0": e.t0, "t1": e.t1, "do": DO[e.kind], "id": e.parcel_id, "path": path, "arm": [tg, *i["src"], e.t1 - i.get("back_s", 0), *i["dest"]]})
        if e.kind != "read_label":
            by[e.parcel_id]["moves"].append([round(tg, 1), round(e.t1 - i.get("back_s", 0), 1), *i["dest"]])
        if e.kind == "side_place":
            by[e.parcel_id]["endT"] = round(e.t1 - i["back_s"], 1)
    return {"L": L, "W": W, "ax": site.ax, "ay": site.ay, "items": items, "bots": bots, "total": tl.total_s, "policy": rules.search.policy}


def render(data: dict) -> str:
    tpl = (Path(__file__).parent / "replay_template.html").read_text(encoding="utf-8")
    return tpl.replace("/*DATA*/", json.dumps(data, ensure_ascii=False, default=lambda v: round(float(v), 3)))
