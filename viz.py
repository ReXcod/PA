"""viz.py — True-scale 35-storey 3D virtual tower visualization (Plotly).
Shows TK-101, transfer pumps P-101A/B, DN80 riser, TK-201, booster P-201A/B,
gravity downcomer, PRV stations, and all 35 floors color-coded by live pressure."""

import numpy as np
import plotly.graph_objects as go
from config import N_FLOORS, FLOOR_HEIGHT_M, FLOOR_Z, TK101, TK201, ZONES, PRESSURE_MIN_BAR, PRESSURE_MAX_BAR


def _box_mesh(x0, x1, y0, y1, z0, z1, color, opacity=0.85, name="", hover=""):
    """Create a 3D Plotly Mesh3d rectangular prism."""
    xs = [x0, x1, x1, x0, x0, x1, x1, x0]
    ys = [y0, y0, y1, y1, y0, y0, y1, y1]
    zs = [z0, z0, z0, z0, z1, z1, z1, z1]
    i = [7, 0, 0, 0, 4, 4, 6, 6, 4, 0, 3, 2]
    j = [3, 4, 1, 2, 5, 6, 5, 2, 0, 1, 6, 3]
    k = [0, 7, 2, 3, 6, 7, 1, 1, 5, 5, 7, 6]
    return go.Mesh3d(
        x=xs, y=ys, z=zs, i=i, j=j, k=k,
        color=color, opacity=opacity, name=name,
        hovertext=hover, hoverinfo="text" if hover else "skip",
        flatshading=True, showscale=False,
    )


def _pressure_color(p: float) -> str:
    if p < PRESSURE_MIN_BAR:
        return "#2166ac"   # Blue: under-pressurized (< 1.3 bar)
    if p <= PRESSURE_MAX_BAR:
        return "#1a9850"   # Green: compliant (1.3–4.0 bar)
    return "#d73027"       # Red: over-pressurized (> 4.0 bar)


def render_3d_tower(R: dict, idx: int, xray: bool = True, leak_floor: int | None = None) -> go.Figure:
    """Render the interactive 35-storey 3D tower at timestep index `idx`."""
    df = R["df"]
    r = df.iloc[idx]
    p_fl = R["P"][idx]

    traces = []
    wall_op = 0.28 if xray else 0.78

    # --- 1. 35 Residential Floors (color-coded by live pressure) ---
    for fl in range(1, N_FLOORS + 1):
        z0 = (fl - 1) * FLOOR_HEIGHT_M
        z1 = z0 + FLOOR_HEIGHT_M - 0.18
        p_val = p_fl[fl - 1]
        col = "#ff9800" if (leak_floor == fl) else _pressure_color(p_val)
        op = 0.85 if (leak_floor == fl) else wall_op
        z_num = next(z for z, cfg in ZONES.items() if fl in cfg["floors"])
        hover = f"Floor {fl} (Zone {z_num})<br>Elev: +{FLOOR_Z[fl-1]:.1f} m<br>Pressure: {p_val:.2f} bar"
        if leak_floor == fl:
            hover += "<br><b>ACTIVE PIPE LEAK</b>"
        traces.append(_box_mesh(0, 14, 0, 14, z0, z1, col, opacity=op, hover=hover))

    # --- 2. Ground Tank TK-101 (Basement, x=-10..-3, z=-3.5..+0.5) ---
    lt101 = r["TK101_true_pct"]
    z_w101 = TK101["base_m"] + (lt101 / 100.0) * TK101["height_m"]
    traces.append(_box_mesh(-10, -3, 3, 11, TK101["base_m"], TK101["base_m"] + TK101["height_m"],
                            "#cbd5e1", opacity=0.22, hover=f"TK-101 Ground Tank ({lt101:.1f}%)"))
    if lt101 > 1.0:
        traces.append(_box_mesh(-9.8, -3.2, 3.2, 10.8, TK101["base_m"], z_w101,
                                "#0284c7", opacity=0.82, hover=f"TK-101 Water: {lt101:.1f}%"))

    # --- 3. Roof Tank TK-201 (Roof slab +107.0..+110.0 m) ---
    lt201 = r["TK201_true_pct"]
    z_w201 = TK201["base_m"] + (lt201 / 100.0) * TK201["height_m"]
    traces.append(_box_mesh(3, 11, 3, 11, TK201["base_m"], TK201["inlet_m"],
                            "#cbd5e1", opacity=0.25, hover=f"TK-201 Roof Tank ({lt201:.1f}%)"))
    if lt201 > 1.0:
        traces.append(_box_mesh(3.2, 10.8, 3.2, 10.8, TK201["base_m"], z_w201,
                                "#0ea5e9", opacity=0.85, hover=f"TK-201 Water: {lt201:.1f}%"))

    # --- 4. DN80 Vertical Riser (P-101A/B -> TK-201) ---
    riser_active = (r["P101A_run"] == 1 or r["P101B_run"] == 1) and (r["XV_201_open"] == 1)
    riser_col = "#00bcd4" if riser_active else "#475569"
    traces.append(go.Scatter3d(
        x=[-3.0, -1.5, -1.5, 3.0],
        y=[7.0, 7.0, 7.0, 7.0],
        z=[-3.0, -3.0, 110.0, 110.0],
        mode="lines",
        line=dict(color=riser_col, width=7 if riser_active else 4),
        name="DN80 Riser (80-PW-201)",
        hovertext=f"DN80 Riser | FT-202: {r['FT_202_Lps']:.2f} L/s | PT-201: {r['PT_201_bar']:.1f} bar",
        hoverinfo="text",
    ))

    # --- 5. Gravity Downcomer (TK-201 -> PRV-301/302/303 -> Fl 1) ---
    traces.append(go.Scatter3d(
        x=[11.0, 15.2, 15.2],
        y=[7.0, 7.0, 7.0],
        z=[107.0, 107.0, 1.5],
        mode="lines",
        line=dict(color="#1d4ed8", width=6),
        name="Gravity Downcomer",
        hovertext="Gravity Downcomer (Zones 1–3)",
        hoverinfo="text",
    ))

    # --- 6. Equipment & PRV Station Markers ---
    p101_on = (r["P101A_run"] == 1 or r["P101B_run"] == 1)
    p201_on = (r["P201A_run"] == 1 or r["P201B_run"] == 1)
    eq_x = [-1.5, 11.5, 15.2, 15.2, 15.2]
    eq_y = [7.0, 11.5, 7.0, 7.0, 7.0]
    eq_z = [-3.0, 107.2, ZONES[3]["ref_z"], ZONES[2]["ref_z"], ZONES[1]["ref_z"]]
    eq_labels = [
        f"P-101A/B ({'RUN' if p101_on else 'OFF'})",
        f"P-201A/B ({'RUN' if p201_on else 'OFF'})",
        f"PRV-301 ({r['PT_302_bar']:.2f} b)",
        f"PRV-302 ({r['PT_303_bar']:.2f} b)",
        f"PRV-303 ({r['PT_304_bar']:.2f} b)",
    ]
    eq_cols = [
        "#16a34a" if p101_on else "#64748b",
        "#16a34a" if p201_on else "#64748b",
        "#0f172a",
        "#0f172a",
        "#dc2626" if r["PSV_drain_Lps"] > 0 else "#0f172a",
    ]
    traces.append(go.Scatter3d(
        x=eq_x, y=eq_y, z=eq_z,
        mode="markers+text",
        marker=dict(size=7, color=eq_cols, symbol="diamond"),
        text=eq_labels,
        textposition="middle right",
        textfont=dict(size=10, color="#0f172a"),
        name="Pumps & PRVs",
        hoverinfo="text",
    ))

    fig = go.Figure(data=traces)
    fig.update_layout(
        height=640,
        margin=dict(l=0, r=0, t=20, b=0),
        showlegend=False,
        scene=dict(
            xaxis=dict(title="X (m)", range=[-14, 24], showgrid=True),
            yaxis=dict(title="Y (m)", range=[-4, 20], showgrid=True),
            zaxis=dict(title="Elevation (m)", range=[-6, 116], showgrid=True),
            aspectmode="manual",
            aspectratio=dict(x=0.85, y=0.65, z=2.1),
            camera=dict(eye=dict(x=1.65, y=-1.85, z=0.55)),
        ),
    )
    return fig
