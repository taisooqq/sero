import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "robot" / "description"))
import build  # noqa: E402

from sero.core.models import TruckSpec  # noqa: E402
from sero.core.rules import DEFAULT_TRUCK  # noqa: E402

P = yaml.safe_load((ROOT / "robot" / "description" / "params.yaml").read_text(encoding="utf-8"))
TRUCK = TruckSpec.load(DEFAULT_TRUCK)


def test_urdf_is_valid_tree():
    root = ET.fromstring(build.build_urdf(P))
    links = {l.get("name") for l in root.findall("link")}
    joints = root.findall("joint")
    children = [j.find("child").get("link") for j in joints]
    assert len(children) == len(set(children)), "링크가 두 부모를 가짐"
    assert links - set(children) == {"base_link"}, "뿌리 링크는 base_link 하나"
    names = {j.get("name") for j in joints}
    assert {"turret_yaw", "lift", "shoulder_pitch", "elbow1_pitch", "elbow2_pitch", "telescope",
            "wrist_pitch", "wrist_rot", "support_leg_extend"} <= names


def test_reach_lower_deeper_and_below_ceiling():
    rows = build.reach_table(P, TRUCK)
    hs = [h for _, h in rows]
    assert all(0 < h <= TRUCK.max_stack_height for h in hs)
    assert hs[0] <= hs[-1], "맨 안쪽이 문 쪽보다 높게 닿으면 이상함"


def test_longer_leg_reaches_higher_inside():
    import copy
    Q = copy.deepcopy(P)
    Q["support_leg"]["length_max"] += 0.4
    assert build.reach_table(Q, TRUCK)[5][1] > build.reach_table(P, TRUCK)[5][1]
