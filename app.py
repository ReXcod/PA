"""app.py — Tower 1 (35-Storey) Domestic Water-Supply Physics Twin & Visualization.
Aligned 1:1 with ISA-5.1 P&ID PA-PID-001 (Rev 1) and IS 1172 / NBC 2016.
Run locally: streamlit run app.py"""

import numpy as np
import streamlit as st
import plotly.graph_objects as go
from plotly.subplots import make_subplots

from config import (
    DT, N_FLOORS, N_TOWERS, TK101, TK201, P101, P201,
    PRESSURE_MIN_BAR, PRESSURE_MAX_BAR, THERMO_LIFT_FLOOR_KWH_KL,
)
from hydraulics import system_head_m, pump_head_m, static_design_profile
from sim import simulate
from viz import render_3d_tower

st.set_page_config(page_title="Tower 1 Water-Supply Physics Twin (PA-PID-001)", layout="wide")
st.title("35-Storey Domestic Water-Supply Physics Twin (PA-PID-001 Rev 1)")
st.caption(
    "Deterministic hydraulic & local control simulation (IS 1172 / NBC 2016 · 63.0 kL/day/tower). "
    "Domestic potable loop only; flushing and fire water are physically segregated. Design assumptions, not site data."
)

# --- Sidebar Controls ---
sb = st.sidebar
sb.header("Plant Configuration")
pilot = sb.toggle(
    "Pilot mode — 1-tower TK-101 share (70 kL gross / 63 kL usable of 350 kL campus tank)",
    value=True,
)
plc_mode = sb.selectbox("PLC-101 Mode", ["AUTO", "LOCAL", "OFF"], index=0)
init_tk101 = sb.slider("Initial TK-101 Level (%)", 15, 90, 70)
init_tk201 = sb.slider("Initial TK-201 Level (%)", 20, 85, 65)

sb.divider()
sb.header("Physical Fault Injection")
FAULT_LABELS = {
    "leak": "Pipe leak (selectable floor & rate)",
    "p101a_fail": "P-101A fails to start (15 s FT-201 proof -> B)",
    "xv_stuck": "XV-201 stuck closed (RO-101 recirc -> I-3 trip)",
    "muni_out": "Municipal supply outage (6 h)",
    "muni_overfill": "Municipal overfill (tests hardwired I-1)",
    "lt201_freeze": "LT-201 frozen at 35% (tests hardwired I-4)",
    "prv303_fail": "PRV-303 stuck open (PSV-303 relief lift)",
    "estop_transfer": "Hardwired E-STOP HS-100 (P-101A/B, 1 h)",
    "estop_booster": "Hardwired E-STOP HS-200 (P-201A/B, 1 h)",
    "power": "Power outage (1 h -> SR-FC valves + staggered start)",
}
faults = {}
for k, label in FAULT_LABELS.items():
    if sb.checkbox(label, key=f"chk_{k}"):
        faults[k] = sb.slider(f"{k} start hour", 0.0, 22.0, 6.0, 0.25, key=f"sl_{k}")

leak_floor = sb.slider("Leak floor (1–35)", 1, N_FLOORS, 5)
leak_lps = sb.slider("Leak rate (L/s)", 0.1, 2.0, 0.5, 0.1)
reset_in = sb.number_input("Manual local SIS reset hour (0 = no reset)", 0.0, 23.9, 0.0, 0.25)
reset_hour = reset_in if reset_in > 0.0 else None


@st.cache_data(show_spinner=False)
def run_sim(faults_items, pilot_flag, mode_str, l_fl, l_rate, i101, i201, rst):
    return simulate(
        dict(faults_items),
        pilot=pilot_flag,
        plc_mode=mode_str,
        leak_floor=l_fl,
        leak_lps=l_rate,
        init_tk101_pct=i101,
        init_tk201_pct=i201,
        reset_hour=rst,
    )


R = run_sim(tuple(sorted(faults.items())), pilot, plc_mode, leak_floor, leak_lps, init_tk101, init_tk201, reset_hour)
df, P = R["df"], R["P"]
n_active = R["n_towers_active"]

# --- Time Scrubber & Live SCADA Status Strip ---
hr = st.slider("Inspection Time of Day (hours)", 0.0, 23.99, 8.0, 0.05)
idx = min(int(round(hr * 3600.0 / DT)), len(df) - 1)
r = df.iloc[idx]

p101_state = "P-101A RUN" if r["P101A_run"] else ("P-101B RUN" if r["P101B_run"] else "OFF")
p201_state = "P-201A RUN" if r["P201A_run"] else ("P-201B RUN" if r["P201B_run"] else "OFF")
active_sis = [f"I-{j}" for j in range(1, 6) if r[f"I{j}_trip"] == 1]

c_s1, c_s2, c_s3, c_s4, c_s5, c_s6 = st.columns(6)
c_s1.metric("PLC-101 Mode", plc_mode, f"{'Pilot (1T)' if pilot else 'Campus (5T)'}")
c_s2.metric("Transfer Skid", p101_state, f"N={r['P101_N']:.2f} | {r['JT_101_kW']:.1f} kW")
c_s3.metric("Zone 4 Booster", p201_state, f"PT-301: {r['PT_301_bar']:.2f} bar")
c_s4.metric("SR-FC Valves", f"XV-101: {'OPEN' if r['XV_101_open'] else 'SHUT'}", f"XV-201: {'OPEN' if r['XV_201_open'] else 'SHUT'}")
c_s5.metric("Tank Levels", f"TK-101: {r['TK101_true_pct']:.1f}%", f"TK-201: {r['TK201_true_pct']:.1f}%")
c_s6.metric("Hardwired SIS", "TRIPPED: " + ",".join(active_sis) if active_sis else "NORMAL (0 Trips)",
            "Latched until reset" if active_sis else "I-1..I-5 Healthy")

tab1, tab2, tab3, tab4 = st.tabs([
    "1. 3D Virtual Tower",
    "2. Hydraulics & Pump Curves",
    "3. Process Trends",
    "4. KPI Dashboard & Event Log",
])

# --- TAB 1: Interactive 3D Virtual Tower ---
with tab1:
    xray = st.toggle("X-ray walls (show riser, downcomer & tanks)", True)
    active_leak_fl = leak_floor if ("leak" in faults and hr >= faults["leak"]) else None
    st.plotly_chart(render_3d_tower(R, idx, xray=xray, leak_floor=active_leak_fl), use_container_width=True)
    st.caption(
        "True-scale 35-storey tower (+107.0 m roof slab). Floor color: Blue < 1.3 bar | Green 1.3–4.0 bar | Red > 4.0 bar | Orange = active leak floor."
    )

# --- TAB 2: 35-Floor Pressure Profile & Transfer Pump H-Q Curve ---
with tab2:
    col_l, col_r = st.columns(2)
    static_p = static_design_profile()
    base_p = R["P_base"][idx]

    def _pcol(p):
        return "#2166ac" if p < PRESSURE_MIN_BAR else ("#1a9850" if p <= PRESSURE_MAX_BAR else "#d73027")

    fig_p = go.Figure([
        go.Scatter(x=P[idx], y=list(range(1, N_FLOORS + 1)), mode="lines+markers",
                   name="4-Zone Controlled (Dynamic)", marker=dict(color=[_pcol(v) for v in P[idx]], size=7)),
        go.Scatter(x=static_p, y=list(range(1, N_FLOORS + 1)), mode="lines",
                   name="Static Design Profile", line=dict(dash="dot", color="#475569")),
        go.Scatter(x=base_p, y=list(range(1, N_FLOORS + 1)), mode="lines",
                   name="Unzoned Gravity Baseline", line=dict(dash="dash", color="#94a3b8")),
    ])
    fig_p.add_vline(x=PRESSURE_MIN_BAR, line_color="#dc2626", line_dash="dash", annotation_text="1.3 bar min")
    fig_p.add_vline(x=PRESSURE_MAX_BAR, line_color="#dc2626", line_dash="dash", annotation_text="4.0 bar max")
    fig_p.update_layout(
        title=f"35-Floor Pressure Profile at t = {hr:.2f} h",
        xaxis_title="Pressure (barg)", yaxis_title="Floor", height=560,
        legend=dict(orientation="h", y=1.08),
    )
    col_l.plotly_chart(fig_p, use_container_width=True)

    # Right: P-101A/B H-Q Curve vs. Dynamic System Head Curve
    q_grid = np.linspace(0, 50, 100)
    tk101_water_z = TK101["base_m"] + (r["TK101_true_pct"] / 100.0) * TK101["height_m"]
    stat_lift = TK201["inlet_m"] - tk101_water_z
    n_live = float(r["P101_N"])
    n_plot = n_live if n_live > 0.0 else 1.0
    curve_lbl = f"P-101A/B Live Curve (N={n_live:.2f})" if n_live > 0.0 else "P-101A/B OFF (Rated N=1.00 Ref)"

    fig_hq = go.Figure([
        go.Scatter(x=q_grid, y=[pump_head_m(q, n_plot) for q in q_grid], name=curve_lbl, line=dict(color="#0284c7", width=2.5)),
        go.Scatter(x=q_grid, y=[system_head_m(q, stat_lift, n_active) for q in q_grid],
                   name=f"System Curve ({n_active} Tower{'s' if n_active > 1 else ''})", line=dict(color="#0f172a", width=2)),
        go.Scatter(x=[P101["q_bep_m3h"] * n_plot], y=[P101["h_bep_m"] * (n_plot ** 2)],
                   mode="markers", name="BEP", marker=dict(symbol="star", size=14, color="#f59e0b")),
    ])
    fig_hq.add_vline(x=P101["mcsf_m3h"], line_color="#64748b", line_dash="dot", annotation_text="MCSF")
    fig_hq.add_vline(x=P101["runout_m3h"], line_color="#dc2626", line_dash="dot", annotation_text="Runout")
    if n_live > 0.0:
        fig_hq.add_scatter(x=[r["P101_Q_m3h"]], y=[r["P101_H_m"]], mode="markers",
                           name="Live Operating Point", marker=dict(size=13, color="#dc2626"))
    fig_hq.update_layout(
        title=f"Transfer Pump H–Q Curve (Static Lift = {stat_lift:.1f} m)",
        xaxis_title="Flow Q (m³/h)", yaxis_title="Head (m)", yaxis_range=[0, 165], height=560,
        legend=dict(orientation="h", y=1.08),
    )
    col_r.plotly_chart(fig_hq, use_container_width=True)

# --- TAB 3: Full-Resolution Process Trends (Preserves Fast 15-s & PSV/PSHH Transients) ---
with tab3:
    groups = [
        ("Tank Levels (%)", ["TK101_true_pct", "LT_201_pct", "TK201_true_pct"]),
        ("Transfer & Supply Flows (L/s)", ["FT_001_Lps", "FT_201_Lps", "FT_202_Lps", "Recirc_Lps", "PSV_drain_Lps"]),
        ("Zone Flows (L/s)", ["FT_301_Lps", "FT_302_Lps", "FT_303_Lps", "FT_304_Lps"]),
        ("Pressures (barg)", ["PT_101_bar", "PT_201_bar", "PT_301_bar", "PT_302_bar", "PT_303_bar", "PT_304_bar"]),
        ("Electrical Power (kW)", ["JT_101_kW", "JT_201_kW"]),
    ]
    fig_tr = make_subplots(rows=len(groups), cols=1, shared_xaxes=True,
                           subplot_titles=[g[0] for g in groups], vertical_spacing=0.045)
    for row_i, (_, cols) in enumerate(groups, 1):
        for col_name in cols:
            fig_tr.add_scatter(x=df["hour"], y=df[col_name], name=col_name, row=row_i, col=1)
    fig_tr.add_vline(x=hr, line_dash="dot", line_color="#dc2626")
    fig_tr.update_layout(height=1100, xaxis5_title="Time of Day (hours)")
    st.plotly_chart(fig_tr, use_container_width=True)

# --- TAB 4: KPI Dashboard, Baseline Comparison & Telemetry Export ---
with tab4:
    s = R["summary"]
    m1, m2, m3, m4 = st.columns(4)
    m1.metric("35-Floor Compliance", f"{s['comp_ctrl']:.1f}%", f"vs {s['comp_base']:.1f}% unzoned")
    m2.metric("Transfer Energy", f"{s['sei_transfer']:.3f} kWh/kL", f"Floor: {THERMO_LIFT_FLOOR_KWH_KL:.3f}")
    m3.metric("Unexplained Water", f"{s['uwb_pct']:.2f}%", f"Leak: {s['vol_leak_kl']:.2f} kL | PSV: {s['vol_psv_kl']:.2f} kL")
    m4.metric("Overflows / Dry-Runs", f"{s['overflow_total']} / {s['dryrun_total']}", f"Peak P-101 starts: {s['peak_starts_p101']}/h")

    st.subheader("Master KPI Scorecard (Controlled vs. Unzoned Fixed-Speed Baseline)")
    st.dataframe(R["kpis"], hide_index=True, use_container_width=True)

    st.subheader("Interlock & Process Event Log")
    st.dataframe(R["events"], hide_index=True, use_container_width=True)

    # Full PA-PID-001 tagged telemetry CSV export (ready for Phase 2 analytics)
    export_df = df.copy()
    for fl in range(N_FLOORS):
        export_df[f"F{fl+1:02d}_bar"] = np.round(P[:, fl], 3)

    c_dl1, c_dl2 = st.columns(2)
    c_dl1.download_button(
        "Download Telemetry CSV (PA-PID-001 Schema)",
        export_df.to_csv(index=False),
        file_name="tower1_telemetry_pa_pid_001.csv",
        mime="text/csv",
    )
    c_dl2.download_button(
        "Download Event Log CSV",
        R["events"].to_csv(index=False),
        file_name="tower1_events_pa_pid_001.csv",
        mime="text/csv",
    )
