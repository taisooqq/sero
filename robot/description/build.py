"""params.yaml → URDF + 도달 높이 표 + 3D 확인 화면.

    uv run python robot/description/build.py

만드는 파일 (같은 폴더)
  sero_crane.urdf  ROS 2 / Gazebo / MoveIt 2에서 쓸 로봇 모델 (상자·원기둥으로 된 단순 모델)
  reach.yaml       깊이별로 로봇이 택배를 놓을 수 있는 최대 높이 → rules/loading.yaml의 robot_reach에 쓴다
  viewer.html      관절 슬라이더로 움직여 보는 3D 화면 (인터넷 없이 열림, robot/preview의 three.js 사용)

도달 높이 계산 (단순 평면 모델, docs/architecture.md 2-1)
  - 팔은 뒷문 밖에서 뻗는다. 짐칸 안에서는 팔꿈치1 이후(mid + fore + 망원)가 수평으로 들어간다.
  - 택배는 흡착판 아래에 매달려 들어가므로 (팔 두께/2 + 손목→흡착면) 만큼 천장과 띄워야 한다.
  - 깊이 들어갈수록 팔꿈치1을 앞으로 내밀어야 하고(위팔이 눕는다), 그만큼 팔 높이가 낮아진다.
  - 짐칸 안으로 support_leg.required_beyond 이상 들어가면 받침바퀴가 바닥을 짚어야 하므로
    팔 높이 ≤ 바닥 + 받침다리 최대 길이.
"""
from __future__ import annotations

import base64
import json
import math
import sys
from pathlib import Path
from xml.sax.saxutils import escape

import yaml

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
sys.path.insert(0, str(ROOT))
from sero.core.models import TruckSpec  # noqa: E402
from sero.core.rules import DEFAULT_TRUCK  # noqa: E402

TRUCK_FLOOR = 0.78  # 1톤 탑차 짐칸 바닥 높이 (가정)


# ── URDF ─────────────────────────────────────────────────
class U:
    def __init__(self, name: str):
        self.parts = [f'<?xml version="1.0"?>\n<!-- params.yaml에서 build.py가 만든 파일. 직접 고치지 말 것 -->\n<robot name="{name}">']
        self.parts.append('  <material name="body"><color rgba="0.93 0.55 0.13 1"/></material>\n'
                          '  <material name="dark"><color rgba="0.2 0.22 0.25 1"/></material>\n'
                          '  <material name="metal"><color rgba="0.7 0.72 0.75 1"/></material>\n'
                          '  <material name="cup"><color rgba="0.1 0.1 0.1 1"/></material>')

    def link(self, name, geoms=(), mass=1.0):
        s = [f'  <link name="{name}">']
        for g in geoms:
            s.append(self._visual(*g))
        if geoms:
            s.append(self._visual(*geoms[0]).replace("<visual>", "<collision>").replace("</visual>", "</collision>")
                     .replace(f'<material name="{geoms[0][3]}"/>', ""))
        s.append(f'    <inertial><mass value="{mass}"/><inertia ixx="0.01" ixy="0" ixz="0" iyy="0.01" iyz="0" izz="0.01"/></inertial>')
        s.append("  </link>")
        self.parts.append("\n".join(s))

    @staticmethod
    def _visual(kind, size, xyz, mat, rpy=(0, 0, 0)):
        if kind == "box":
            geo = f'<box size="{size[0]:.4f} {size[1]:.4f} {size[2]:.4f}"/>'
        else:
            geo = f'<cylinder radius="{size[0]:.4f}" length="{size[1]:.4f}"/>'
        return (f'    <visual><origin xyz="{xyz[0]:.4f} {xyz[1]:.4f} {xyz[2]:.4f}" rpy="{rpy[0]:.4f} {rpy[1]:.4f} {rpy[2]:.4f}"/>'
                f'<geometry>{geo}</geometry><material name="{mat}"/></visual>')

    def joint(self, name, kind, parent, child, xyz, axis=(0, 0, 1), lim=None, rpy=(0, 0, 0)):
        s = [f'  <joint name="{name}" type="{kind}">', f'    <parent link="{parent}"/><child link="{child}"/>',
             f'    <origin xyz="{xyz[0]:.4f} {xyz[1]:.4f} {xyz[2]:.4f}" rpy="{rpy[0]:.4f} {rpy[1]:.4f} {rpy[2]:.4f}"/>']
        if kind != "fixed":
            s.append(f'    <axis xyz="{axis[0]} {axis[1]} {axis[2]}"/>')
        if lim:
            s.append(f'    <limit lower="{lim[0]:.4f}" upper="{lim[1]:.4f}" effort="500" velocity="1.0"/>')
        s.append("  </joint>")
        self.parts.append("\n".join(s))

    def text(self):
        return "\n".join(self.parts) + "\n</robot>\n"


def build_urdf(P: dict) -> str:
    b, o, tu, li, a, leg, g = (P[k] for k in ("base", "outrigger", "turret", "lift", "arm", "support_leg", "gripper"))
    u = U(P["name"])
    zc = b["clearance"] + b["height"] / 2
    u.link("base_link", [("box", (b["length"], b["width"], b["height"]), (0, 0, zc), "body")], mass=250)
    # 바퀴
    wr = b["wheel_radius"]
    for i, (sx, sy) in enumerate([(1, 1), (1, -1), (-1, 1), (-1, -1)]):
        n = f"wheel_{i}"
        u.link(n, [("cyl", (wr, 0.06), (0, 0, 0), "dark", (math.pi / 2, 0, 0))], mass=3)
        u.joint(f"{n}_joint", "continuous", "base_link", n, (sx * (b["length"] / 2 - 0.15), sy * (b["width"] / 2 + 0.03), wr), (0, 1, 0))
    # 아웃트리거 (옆으로 펴지는 다리)
    for i, (sx, sy) in enumerate([(1, 1), (1, -1), (-1, 1), (-1, -1)]):
        n = f"outrigger_{i}"
        beam = 0.45
        u.link(n, [("box", (0.08, beam, 0.06), (0, sy * beam / 2, 0), "metal"),
                   ("box", (o["pad"], o["pad"], 0.03), (0, sy * beam, -b["clearance"] - 0.06 + 0.015 + 0.05), "dark")], mass=8)
        u.joint(f"{n}_joint", "prismatic", "base_link", n,
                (sx * (b["length"] / 2 - 0.08), sy * (b["width"] / 2 - beam + 0.05), b["clearance"] + 0.05), (0, sy, 0), (0, o["extend_max"]))
    # 회전대
    tz = b["clearance"] + b["height"]
    u.link("turret_link", [("cyl", (tu["radius"], tu["height"]), (0, 0, tu["height"] / 2), "dark")], mass=40)
    u.joint("turret_yaw", "revolute", "base_link", "turret_link", (tu["x"], 0, tz), (0, 0, 1), (-math.pi, math.pi))
    # 리프트: 기둥 바깥(고정) + 안쪽(올라감). 어깨 높이 = shoulder_height_min + lift
    sh0 = li["shoulder_height_min"]
    col_h = sh0 - tz - tu["height"]
    u.link("lift_link", [("box", (0.16, 0.16, col_h + 0.1), (0, 0, -(col_h + 0.1) / 2 + 0.05), "metal")], mass=20)
    u.joint("lift", "prismatic", "turret_link", "lift_link", (0, 0, tu["height"] + col_h), (0, 0, 1), (0, li["travel"]))
    t = a["thickness"]
    u.link("upper_arm", [("box", (a["upper"], t, t), (a["upper"] / 2, 0, 0), "body")], mass=15)
    u.joint("shoulder_pitch", "revolute", "lift_link", "upper_arm", (0, 0, 0), (0, -1, 0), (-0.5, 2.6))
    u.link("mid_arm", [("box", (a["mid"], t * 0.9, t * 0.9), (a["mid"] / 2, 0, 0), "body")], mass=12)
    u.joint("elbow1_pitch", "revolute", "upper_arm", "mid_arm", (a["upper"], 0, 0), (0, -1, 0), (-2.9, 2.9))
    u.link("fore_arm", [("box", (a["fore"], t * 0.8, t * 0.8), (a["fore"] / 2, 0, 0), "body")], mass=8)
    u.joint("elbow2_pitch", "revolute", "mid_arm", "fore_arm", (a["mid"], 0, 0), (0, -1, 0), (-2.9, 2.9))
    u.link("fore_inner", [("box", (a["fore"], t * 0.55, t * 0.55), (a["fore"] / 2, 0, 0), "metal")], mass=4)
    u.joint("telescope", "prismatic", "fore_arm", "fore_inner", (0, 0, 0), (1, 0, 0), (0, a["telescope_max"]))
    # 받침다리 (팔꿈치2 아래)
    u.link("support_leg", [("box", (0.05, 0.05, leg["length_max"]), (0, 0, -leg["length_max"] / 2), "metal"),
                           ("cyl", (leg["wheel_radius"], 0.04), (0, 0, -leg["length_max"]), "dark", (math.pi / 2, 0, 0))], mass=5)
    u.joint("support_leg_extend", "prismatic", "mid_arm", "support_leg", (a["mid"], 0, leg["length_max"] - 0.05), (0, 0, -1), (0, leg["length_max"] - 0.1))
    # 손목: 숙임(pitch) + 돌림(흡착판을 수직축으로 회전)
    u.link("wrist_link", [("box", (0.08, 0.08, 0.08), (0, 0, 0), "dark")], mass=3)
    u.joint("wrist_pitch", "revolute", "fore_inner", "wrist_link", (a["fore"], 0, 0), (0, -1, 0), (-2.0, 2.0))
    gx, gy, gz = g["plate"]
    drop = g["drop"]
    cups = []
    for r in range(g["cup_rows"]):
        for c in range(g["cup_cols"]):
            cx = (c - (g["cup_cols"] - 1) / 2) * gx / g["cup_cols"]
            cy = (r - (g["cup_rows"] - 1) / 2) * gy / g["cup_rows"]
            cups.append(("cyl", (g["cup_radius"], 0.04), (cx, cy, -drop + 0.02), "cup"))
    u.link("gripper", [("box", (gx, gy, gz), (0, 0, -drop + 0.04 + gz / 2), "dark"),
                       ("box", (0.05, 0.05, drop - 0.08), (0, 0, -(drop - 0.08) / 2), "metal"), *cups], mass=6)
    u.joint("wrist_rot", "revolute", "wrist_link", "gripper", (0, 0, 0), (0, 0, 1), (-math.pi, math.pi))
    u.link("paddle", [("box", (0.02, gy, 0.30), (0, 0, -0.15), "metal")], mass=1.5)
    u.joint("paddle_slide", "prismatic", "gripper", "paddle", (-gx / 2 - 0.02, 0, -drop + 0.04), (0, 0, -1), (0, g["paddle_travel"]))
    return u.text()


# ── 도달 높이 ────────────────────────────────────────────
def reach_table(P: dict, truck: TruckSpec, step_mm: int = 50) -> list[list[int]]:
    """깊이 x(mm, 앞벽=0)마다 택배 윗면을 둘 수 있는 최대 높이(mm, 짐칸 바닥 기준)."""
    a, li, g, leg, dk = P["arm"], P["lift"], P["gripper"], P["support_leg"], P["dock"]
    F, C = TRUCK_FLOOR, TRUCK_FLOOR + truck.H / 1000
    L, d = truck.L / 1000, dk["box_depth_for_reach"]
    hmin, hmax = li["shoulder_height_min"], li["shoulder_height_min"] + li["travel"]
    t, m = a["thickness"], dk["margin"]
    beyond = leg.get("required_beyond", 1.2)
    rows = []
    for x_mm in range(0, truck.L - truck.door_clearance + 1, step_mm):
        x = x_mm / 1000
        inner_face = dk["turret_to_door"] + (L - x)          # 택배 안쪽 면까지 수평 거리 (회전대 축 기준)
        need_tip = inner_face - d / 2                        # 흡착판 중심 위치
        inside = need_tip - dk["turret_to_door"]             # 짐칸 안으로 들어간 길이
        best = None
        ya = C - m - t / 2                                   # 팔 높이(월드)를 위에서부터 내려 본다
        while ya > F + 0.2:
            dz = max(0.0, ya - hmax, hmin - ya)
            if dz <= a["upper"]:
                ex = math.sqrt(a["upper"] ** 2 - dz ** 2)
                tip_max = ex + a["mid"] + a["fore"] + a["telescope_max"]
                leg_ok = inside <= beyond or (ya - F) <= leg["length_max"]
                if tip_max >= need_tip and leg_ok:
                    best = ya
                    break
            ya -= 0.01
        if best is None:
            rows.append([x_mm, 0])
            continue
        top = best - t / 2 - g["drop"] - F
        rows.append([x_mm, int(min(top, truck.max_stack_height / 1000) * 1000)])
    return rows


def simplify(rows: list[list[int]], tol: int = 20) -> list[list[int]]:
    """설정 파일에 넣기 좋게 꺾이는 점만 남긴다."""
    keep = [rows[0]]
    for i in range(1, len(rows) - 1):
        (x0, h0), (x1, h1), (x2, h2) = keep[-1], rows[i], rows[i + 1]
        if abs(h1 - (h0 + (h2 - h0) * (x1 - x0) / (x2 - x0))) > tol:
            keep.append(rows[i])
    keep.append(rows[-1])
    return keep


# ── 3D 확인 화면 ─────────────────────────────────────────
def build_viewer(urdf: str, P: dict, truck: TruckSpec, reach: list[list[int]]) -> str | None:
    nm = ROOT / "robot" / "preview" / "node_modules" / "three"
    files = {"three": nm / "build" / "three.module.js", "three/addons/controls/OrbitControls.js": nm / "examples" / "jsm" / "controls" / "OrbitControls.js"}
    if not all(f.exists() for f in files.values()):
        print("viewer.html 건너뜀: robot/preview에서 npm install 먼저 (three.js 필요)")
        return None
    imap = {k: "data:text/javascript;base64," + base64.b64encode(f.read_bytes()).decode() for k, f in files.items()}
    tpl = (HERE / "viewer_src.html").read_text(encoding="utf-8")
    data = {"urdf": urdf, "truck": {"L": truck.L / 1000, "W": truck.W / 1000, "H": truck.H / 1000, "floor": TRUCK_FLOOR,
                                    "door_x": P["turret"]["x"] + P["dock"]["turret_to_door"]},
            "reach": reach, "params": P}
    return (tpl.replace("/*IMPORTMAP*/", json.dumps({"imports": imap}))
               .replace("/*DATA*/", json.dumps(data, ensure_ascii=False)))


def main() -> None:
    P = yaml.safe_load((HERE / "params.yaml").read_text(encoding="utf-8"))
    truck = TruckSpec.load(DEFAULT_TRUCK)
    urdf = build_urdf(P)
    (HERE / "sero_crane.urdf").write_text(urdf, encoding="utf-8", newline="\n")
    rows = reach_table(P, truck)
    simple = simplify(rows)
    (HERE / "reach.yaml").write_text(
        "# build.py가 params.yaml에서 계산한 도달 높이 — rules/loading.yaml의 robot_reach.height_by_depth_mm에 복사\n"
        f"# [깊이 x(mm, 앞벽=0), 택배 윗면 최대 높이(mm)]\nheight_by_depth_mm: {json.dumps(simple)}\n", encoding="utf-8", newline="\n")
    print("URDF:", (HERE / "sero_crane.urdf").relative_to(ROOT).as_posix(), f"(관절 {urdf.count('<joint ')}개)")
    print("도달 높이 (깊이 mm → 최대 높이 mm):", simple)
    html = build_viewer(urdf, P, truck, rows)
    if html:
        (HERE / "viewer.html").write_text(html, encoding="utf-8", newline="\n")
        print("3D 확인:", (HERE / "viewer.html").relative_to(ROOT).as_posix())


if __name__ == "__main__":
    main()
