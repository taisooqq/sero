"""적재 결과 3D 보기 (plotly, 인터넷 없이 열리는 단일 HTML).

슬라이더로 적재 순서대로 쌓이는 과정을 볼 수 있다. 색 = 권역 (D 맨 안쪽 … A 문 쪽), 보라 = 옆문 구역.
"""
from __future__ import annotations

import html

import plotly.graph_objects as go

from sero.core.models import Parcel, Placement, TruckSpec
from sero.planner.session import PlanResult

COLORS = {"D": "#3b5bdb", "C": "#2f9e44", "B": "#f08c00", "A": "#e03131", "side": "#9c36b5"}
NAMES = {"D": "D권역 (맨 안쪽·마지막 배송)", "C": "C권역", "B": "B권역", "A": "A권역 (문 쪽·첫 배송)", "side": "옆문 구역 (소형)"}
# 상자 8꼭짓점 → 삼각형 12개
I = [0, 0, 4, 4, 0, 0, 2, 2, 0, 0, 1, 1]
J = [1, 2, 5, 6, 1, 5, 3, 7, 3, 7, 2, 6]
K = [2, 3, 6, 7, 5, 4, 7, 6, 7, 4, 6, 5]
EDGES = [(0, 1), (1, 2), (2, 3), (3, 0), (4, 5), (5, 6), (6, 7), (7, 4), (0, 4), (1, 5), (2, 6), (3, 7)]


def _corners(x0, y0, z0, x1, y1, z1):
    return [(x0, y0, z0), (x1, y0, z0), (x1, y1, z0), (x0, y1, z0),
            (x0, y0, z1), (x1, y0, z1), (x1, y1, z1), (x0, y1, z1)]


def _group(c: Placement) -> str:
    return "side" if c.door == "side" else c.zone


def _traces(pl: list[Placement], P: dict[str, Parcel], upto: int) -> list:
    out = []
    for g in ("D", "C", "B", "A", "side"):
        xs, ys, zs, ii, jj, kk, tx = [], [], [], [], [], [], []
        ex, ey, ez = [], [], []
        for c in pl:
            if _group(c) != g or c.load_index > upto:
                continue
            p = P[c.parcel_id]
            n = len(xs)
            vs = _corners(c.x, c.y, c.z, c.x1, c.y1, c.z1)
            tip = (f"#{c.load_index} {c.parcel_id} · {c.stop_code}<br>"
                   f"{'비닐' if p.kind == 'poly' else '상자'} {p.dims.l}×{p.dims.w}×{p.dims.h}mm · {p.weight_kg}kg"
                   f"{' · 파손주의' if p.fragile else ''}<br>배송순서 그룹 {c.rank} · {'옆문' if c.door == 'side' else '뒷문'}")
            for v in vs:
                xs.append(v[0]); ys.append(v[1]); zs.append(v[2]); tx.append(tip)
            ii += [n + a for a in I]; jj += [n + b for b in J]; kk += [n + d for d in K]
            for a, b in EDGES:
                ex += [vs[a][0], vs[b][0], None]; ey += [vs[a][1], vs[b][1], None]; ez += [vs[a][2], vs[b][2], None]
        out.append(go.Mesh3d(x=xs, y=ys, z=zs, i=ii, j=jj, k=kk, color=COLORS[g], opacity=0.85 if g != "side" else 0.9,
                             flatshading=True, name=NAMES[g], showlegend=True, hovertext=tx, hoverinfo="text",
                             legendgroup=g))
        out.append(go.Scatter3d(x=ex, y=ey, z=ez, mode="lines", line=dict(color="#222", width=2),
                                hoverinfo="skip", showlegend=False, legendgroup=g))
    return out


def _truck(t: TruckSpec) -> list:
    tr = []

    def box(x0, y0, z0, x1, y1, z1, color, name, dash=None):
        vs = _corners(x0, y0, z0, x1, y1, z1)
        ex, ey, ez = [], [], []
        for a, b in EDGES:
            ex += [vs[a][0], vs[b][0], None]; ey += [vs[a][1], vs[b][1], None]; ez += [vs[a][2], vs[b][2], None]
        tr.append(go.Scatter3d(x=ex, y=ey, z=ez, mode="lines", line=dict(color=color, width=3, dash=dash),
                               name=name, hoverinfo="name"))

    box(0, 0, 0, t.L, t.W, t.H, "#555", "짐칸")
    box(t.L - t.door_clearance, 0, 0, t.L, t.W, t.max_stack_height, "#e03131", "문 앞 여유 공간", "dash")
    box(t.side_x0, t.side_y0, 0, t.side_x1, t.W, t.max_stack_height, "#9c36b5", "옆문 구역", "dash")
    tr.append(go.Scatter3d(x=[0, t.L], y=[t.W / 2, t.W / 2], z=[t.H + 80, t.H + 80], mode="text",
                           text=["앞벽 (운전석)", "뒷문"], textfont=dict(size=14), hoverinfo="skip", showlegend=False))
    return tr


def render(t: TruckSpec, res: PlanResult, P: dict[str, Parcel], metrics: dict, step: int = 5) -> str:
    pl = sorted(res.placements, key=lambda c: c.load_index)
    n = len(pl)
    base = _truck(t)
    marks = list(range(step, n, step)) + [n]
    frames = [go.Frame(data=_traces(pl, P, k), name=str(k), traces=list(range(len(base), len(base) + 10)))
              for k in marks]
    fig = go.Figure(data=base + _traces(pl, P, n), frames=frames)
    fig.update_layout(
        scene=dict(aspectmode="data", xaxis_title="x: 앞벽 → 뒷문 (mm)", yaxis_title="y: 왼쪽 → 옆문 (mm)",
                   zaxis_title="높이 (mm)", camera=dict(eye=dict(x=2.0, y=-1.2, z=1.0))),
        margin=dict(l=0, r=0, t=10, b=0), height=760,
        legend=dict(orientation="h", x=0, y=-0.02, yanchor="top", font=dict(size=11)),
        sliders=[dict(active=len(marks) - 1, currentvalue=dict(prefix="실은 개수: "), pad=dict(t=90),
                      steps=[dict(label=str(k), method="animate",
                                  args=[[str(k)], dict(mode="immediate", frame=dict(duration=0, redraw=True))])
                             for k in marks])],
        updatemenus=[dict(type="buttons", x=0, y=0, xanchor="left", yanchor="top", pad=dict(t=100),
                          buttons=[dict(label="▶ 적재 재생", method="animate",
                                        args=[None, dict(frame=dict(duration=350, redraw=True), fromcurrent=False)])])],
    )
    from sero.cli import METRIC_LABELS
    rows = "".join(f"<tr><td>{html.escape(METRIC_LABELS.get(k, k))}</td><td>{v}</td></tr>" for k, v in metrics.items())
    exc = "".join(f"<li>{html.escape(e.message())}</li>" for e in res.exceptions) or "<li>없음</li>"
    body = fig.to_html(full_html=False, include_plotlyjs=True, auto_play=False, config={"displaylogo": False})
    return f"""<!DOCTYPE html><html lang="ko"><head><meta charset="utf-8"><title>sero P0 적재 계획</title>
<style>body{{font-family:system-ui,'Malgun Gothic',sans-serif;margin:0;display:flex;gap:0}}
aside{{width:290px;padding:14px 16px;border-right:1px solid #ddd;font-size:13px;overflow:auto;height:100vh;box-sizing:border-box}}
main{{flex:1;min-width:0}} h1{{font-size:17px;margin:0 0 10px}} h2{{font-size:14px;margin:16px 0 6px}}
table{{border-collapse:collapse;width:100%}} td{{padding:3px 4px;border-bottom:1px solid #eee}} td:last-child{{text-align:right;font-variant-numeric:tabular-nums}}
ul{{padding-left:18px;margin:0}} li{{margin:4px 0}} p{{color:#555;line-height:1.5}}</style></head>
<body><aside><h1>sero P0 적재 계획</h1>
<p>마지막 배송 택배가 맨 안쪽(앞벽)에, 첫 배송 택배가 뒷문 쪽에 오도록 쌓은 결과예요. 슬라이더나 ▶로 쌓이는 순서를 볼 수 있어요. 상자에 마우스를 올리면 정보가 나와요.</p>
<h2>지표</h2><table>{rows}</table><h2>예외 알림</h2><ul>{exc}</ul></aside><main>{body}</main></body></html>"""
