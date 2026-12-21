"""적재 로봇 3D 시뮬레이션 화면: 적재 계획을 로봇 동작 단계 그대로 재생 (동작·간섭 계산은 planner/loader.py, 힘 계산은 없음)."""
from __future__ import annotations

import base64
import json
import math
from pathlib import Path

from sero.core.models import TruckSpec
from sero.core.rules import ROOT
from sero.planner.jib import Jib
from sero.planner.loader import HOME_Y, HOVER, TRAY, load_only
from sero.planner.perception import PileCamera


def build(truck: TruckSpec, res, robot, manifest: dict, pile: dict | None = None, rules=None) -> dict:
    """pile을 주면(일체형) 타워팔이 더미에서 집는 동작까지, 안 주면 적재 동작만."""
    run = res.timeline if robot.kind in ("integrated", "single") and pile else None
    single = robot.kind == "single"
    L, W = truck.L / 1000, truck.W / 1000
    items, order = {}, []
    for c in sorted(res.placements, key=lambda c: c.load_index):
        items[c.parcel_id] = {
            "id": c.parcel_id, "zone": c.zone, "stop": c.stop_code, "kind": manifest[c.parcel_id].kind, "kg": manifest[c.parcel_id].weight_kg,
            "door": c.door, "size": [c.dx / 1000, c.dz / 1000, c.dy / 1000],
            "end": [L - (c.x + c.dx / 2) / 1000, (c.z + c.dz / 2) / 1000, (c.y + c.dy / 2) / 1000 - W / 2]}
    for cyc in ([] if single else run.cycles if run else load_only(res, truck, robot)):
        order.append({"id": cyc.parcel_id, "t0": cyc.t0, "t1": cyc.t1,
                      "ph": [[n, t, p.cart, p.y, p.z, p.ext] for n, t, p in cyc.phases]})
    jib = _jib(run, robot, pile, rules, items, manifest) if run else None
    return {"single": single, "jib": jib, "L": L, "W": W, "H": truck.H / 1000, "side": [truck.side_x0 / 1000, truck.side_x1 / 1000], "tray": TRAY, "home": HOME_Y,
            "hover": HOVER, "items": items, "order": order, "total": run.total_s if run else order[-1]["t1"] if order else 0}


DO = {"place": "짐칸에 밀어 넣기", "scan": "더미 촬영", "read_label": "들어서 송장 확인", "relocate": "옆으로 치우기", "pick": "벨트에 올리기", "reject": "목록 외 택배 분리"}


def _jib(run, robot, pile, rules, items, manifest) -> dict:
    jc = robot.cfg["jib"]
    g = Jib(pile, jc, pile_x0=jc["mast"][0] - 0.7) if robot.kind == "single" else Jib(pile, jc)
    cam = PileCamera(pile, rules.search)
    segs: dict[str, list] = {}
    for a, b in zip(run.keys, run.keys[1:]):
        if b.hold and not a.hold:
            segs.setdefault(b.hold, []).append([b.t, None])
        if a.hold and not b.hold:
            h = pile[a.hold].parcel.dims.h / 1000
            segs[a.hold][-1] = [segs[a.hold][-1][0], b.t, g.mx - b.r * math.cos(b.th), b.y - h, g.mz + b.r * math.sin(b.th)]
    scan = next((e.t1 for e in run.events if e.kind == "scan"), 0.0)
    first = {i: s[0][0] for i, s in segs.items()}
    single = robot.kind == "single"
    drop = {} if single else {e.parcel_id: e.t1 for e in run.events if e.kind == "pick"}
    done = {e.parcel_id: e.t1 - 0.5 for e in run.events if e.kind == "place"} if single else {}
    arrive = {e.parcel_id: e.t1 for e in run.events if e.kind == "convey"}
    P = []
    for pid, it in pile.items():
        d, known = it.parcel.dims, first.get(pid, 1e9)
        if pid in cam.readable:
            known = min(known, max([scan, *(first.get(j, 1e9) for j in cam.occluders[pid])]))
        end = items.get(pid)
        P.append({"id": pid, "size": [d.w / 1000, d.h / 1000, d.l / 1000], "zone": manifest[pid].stop_code[3] if pid in manifest else "X",
                  "kind": it.parcel.kind, "at": [g.pos[pid][0], it.base, g.pos[pid][1]], "segs": segs.get(pid, []), "known": known,
                  "drop": drop.get(pid), "done": done.get(pid), "end": end and end["end"], "arrive": arrive.get(pid), "turn": bool(end and abs(end["size"][0] - d.w / 1000) > 1e-6)})
    return {"mast": robot.cfg["jib"]["mast"], "entry": robot.cfg.get("belt", {}).get("entry_x", 0.0), "pile": P,
            "keys": [[k.t, k.th, k.r, k.y, k.hold, k.by, k.tray] for k in run.keys],
            "ev": [[e.t0, e.t1, ("더미에서 집어 짐칸으로" if single and e.kind == "pick" else DO[e.kind]), e.parcel_id] for e in run.events if e.who == "jib"]}


def render(data: dict) -> str:
    tpl = (Path(__file__).parent / "loading3d_template.html").read_text(encoding="utf-8")
    nm = ROOT / "robot" / "preview" / "node_modules" / "three"
    files = {"three": nm / "build" / "three.module.min.js",
             "three/addons/controls/OrbitControls.js": nm / "examples" / "jsm" / "controls" / "OrbitControls.js"}
    if all(f.exists() for f in files.values()):     # 인터넷 없이 열리게 three.js를 파일 안에 넣음
        imap = {k: "data:text/javascript;base64," + base64.b64encode(f.read_bytes()).decode() for k, f in files.items()}
    else:                                           # robot/preview에서 npm install 전이면 인터넷에서 받음
        imap = {"three": "https://unpkg.com/three@0.160.0/build/three.module.js",
                "three/addons/controls/OrbitControls.js": "https://unpkg.com/three@0.160.0/examples/jsm/controls/OrbitControls.js"}
    return tpl.replace("/*IMPORTMAP*/", json.dumps({"imports": imap})).replace(
        "/*DATA*/", json.dumps(data, ensure_ascii=False, default=float))
