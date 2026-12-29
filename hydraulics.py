"""hydraulics.py — Deterministic hydraulic solver for the 35-storey water-supply system.
Implements Swamee-Jain Darcy-Weisbach friction, centrifugal pump affinity laws,
operating-point intersection, and 35-floor static/dynamic pressure profiles."""

import math
import numpy as np
from config import (
    RHO, G, BAR_PER_M, NU, FLOOR_Z, N_FLOORS, ZONES,
    TK101, TK201, P101, P201, PIPES, PRV_PROTECTION,
)


def darcy_friction_factor(re: float, rel_rough: float) -> float:
    """Swamee-Jain explicit approximation of the Colebrook-White equation."""
    if re < 1e-6:
        return 0.02
    if re < 2300.0:
        return 64.0 / max(re, 1.0)
    term = rel_rough / 3.7 + 5.74 / (re ** 0.9)
    return 0.25 / (math.log10(term) ** 2)


def pipe_head_loss_m(q_m3h: float, diameter_m: float, length_m: float, k_minor: float = 0.0) -> float:
    """Head loss (m) in a circular pipe via Darcy-Weisbach + minor fittings."""
    if q_m3h <= 1e-9:
        return 0.0
    q_m3s = q_m3h / 3600.0
    area = math.pi * (diameter_m ** 2) / 4.0
    vel = q_m3s / area
    re = vel * diameter_m / NU
    f = darcy_friction_factor(re, PIPES["roughness_m"] / diameter_m)
    return (f * (length_m / diameter_m) + k_minor) * (vel ** 2) / (2.0 * G)


def system_head_m(q_total_m3h: float, static_lift_m: float, n_towers_active: int = 1) -> float:
    """Total dynamic head (m) required from P-101A/B discharge to TK-201 inlet.
    q_total_m3h flows through the DN100 campus manifold, then splits equally across
    n_towers_active DN80 vertical risers."""
    n_t = max(1, int(n_towers_active))
    hf_manifold = pipe_head_loss_m(
        q_total_m3h, PIPES["dn100_id_m"], PIPES["dn100_len_m"], PIPES["dn100_k_minor"]
    )
    hf_riser = pipe_head_loss_m(
        q_total_m3h / n_t, PIPES["dn80_id_m"], PIPES["dn80_len_m"], PIPES["dn80_k_minor"]
    )
    return static_lift_m + hf_manifold + hf_riser


def pump_head_m(q_m3h: float, n_speed: float) -> float:
    """Centrifugal pump H-Q curve scaled by VFD speed ratio N via affinity laws."""
    if n_speed <= 0.0:
        return 0.0
    return max(0.0, P101["h0_m"] * (n_speed ** 2) - P101["k_pump"] * (q_m3h ** 2))


def solve_vfd_speed_for_flow(q_target_m3h: float, static_lift_m: float, n_towers_active: int = 1) -> float:
    """Compute required VFD speed ratio N to deliver q_target_m3h against the system curve."""
    h_req = system_head_m(q_target_m3h, static_lift_m, n_towers_active)
    n_sq = (h_req + P101["k_pump"] * (q_target_m3h ** 2)) / P101["h0_m"]
    return min(1.05, max(0.35, math.sqrt(max(0.0, n_sq))))


def solve_operating_point(n_speed: float, static_lift_m: float, n_towers_active: int = 1):
    """Find (Q_m3h, H_m) intersection of pump curve at speed N and system curve via bisection."""
    if n_speed <= 0.0:
        return 0.0, 0.0
    h_shutoff = pump_head_m(0.0, n_speed)
    if h_shutoff <= static_lift_m:
        return 0.0, h_shutoff

    lo, hi = 0.0, P101["runout_m3h"] * max(1.0, n_speed)
    for _ in range(32):
        mid = 0.5 * (lo + hi)
        if pump_head_m(mid, n_speed) > system_head_m(mid, static_lift_m, n_towers_active):
            lo = mid
        else:
            hi = mid
    q_op = 0.5 * (lo + hi)
    h_op = system_head_m(q_op, static_lift_m, n_towers_active)
    return q_op, h_op


def transfer_pump_power_kw(q_m3h: float, h_m: float, n_speed: float) -> float:
    """Electrical input power (kW) measured at JT-101, including parabolic efficiency drop
    away from affinity-scaled BEP and motor/VFD losses."""
    if n_speed <= 0.0:
        return 0.0
    if q_m3h <= 0.05:
        # Churning / dead-head minimum power (~28% rated * N^3)
        return min(P101["rated_kw"], 0.28 * P101["rated_kw"] * (n_speed ** 3))
    q_bep_n = max(1.0, P101["q_bep_m3h"] * n_speed)
    ratio = q_m3h / q_bep_n
    # Smooth efficiency curve peaking at eta_peak near ratio = 1.0
    eta_hyd = P101["eta_peak"] * max(0.32, 1.0 - 0.38 * ((ratio - 1.0) ** 2))
    eta_total = max(0.25, eta_hyd * P101["eta_motor_vfd"])
    p_hyd_kw = (RHO * G * (q_m3h / 3600.0) * h_m) / 1000.0
    return min(P101["rated_kw"] * 1.15, p_hyd_kw / eta_total)


def static_design_profile() -> np.ndarray:
    """Exact 35-floor static design pressure profile (barg) derived purely from config.py."""
    p = np.zeros(N_FLOORS)
    for z_id, z_cfg in ZONES.items():
        for fl in z_cfg["floors"]:
            p[fl - 1] = z_cfg["sp_bar"] + (z_cfg["ref_z"] - FLOOR_Z[fl - 1]) * BAR_PER_M
    return p


def unzoned_gravity_profile(tk201_water_z_m: float) -> np.ndarray:
    """Baseline unzoned pure-gravity pressure profile (no booster, no PRVs) for comparison."""
    return np.array([max(0.0, (tk201_water_z_m - FLOOR_Z[f - 1]) * BAR_PER_M) for f in range(1, N_FLOORS + 1)])


def compute_floor_pressures(
    tk201_water_z_m: float,
    zone_flows_lps: dict,
    booster_active: bool,
    booster_header_bar: float,
    prv303_stuck_open: bool = False,
):
    """Compute live dynamic pressure (barg) on all 35 floors plus PT-301..304 readings
    and PSV-303 relief drain flow (L/s) if PRV-303 fails open."""
    pressures = np.zeros(N_FLOORS)
    pt = {}
    psv_drain_lps = 0.0

    # --- Zone 4 (Floors 30–35): Boosted by P-201A/B + 200 L diaphragm buffer ---
    q_z4 = zone_flows_lps[4]
    if booster_active or booster_header_bar > 0.05:
        p_hdr4 = booster_header_bar
    else:
        # Fallback pure gravity if booster tripped & buffer depleted
        p_hdr4 = max(0.0, (tk201_water_z_m - TK201["base_m"]) * BAR_PER_M)
    pt[301] = p_hdr4
    for fl in ZONES[4]["floors"]:
        # Dynamic friction drop along Zone 4 down-branch
        dp_fric = pipe_head_loss_m(q_z4 * 3.6, PIPES["dn50_id_m"], 2.0 + (35 - fl) * 3.0, 1.5) * BAR_PER_M
        pressures[fl - 1] = max(0.0, p_hdr4 + (TK201["base_m"] - FLOOR_Z[fl - 1]) * BAR_PER_M - dp_fric)

    # --- Zones 3, 2, 1 (Gravity Downcomer + PRV Stations + PSV Relief Protection) ---
    pt_map = {3: 302, 2: 303, 1: 304}
    for z_id in (3, 2, 1):
        z_cfg = ZONES[z_id]
        q_z = zone_flows_lps[z_id]
        # Available upstream gravity pressure at PRV station elevation
        p_in = max(0.0, (tk201_water_z_m - z_cfg["ref_z"]) * BAR_PER_M)

        if z_id == 1 and prv303_stuck_open:
            # PRV-303 fails open -> upstream ~7.9 bar hits outlet header -> PSV-303 lifts at 2.50 bar!
            if p_in > PRV_PROTECTION["psv_set_bar"]:
                p_out = min(p_in, PRV_PROTECTION["psv_full_open_bar"])
                over_ratio = min(1.0, (p_in - PRV_PROTECTION["psv_set_bar"]) / 5.0)
                psv_drain_lps = PRV_PROTECTION["psv_max_drain_lps"] * (0.65 + 0.35 * over_ratio)
            else:
                p_out = p_in
        else:
            # Normal self-acting PRV regulation with minor pressure droop at high flow
            droop = 0.04 * (q_z / 1.5) ** 2
            p_out = min(p_in, max(0.0, z_cfg["sp_bar"] - droop))

        pt[pt_map[z_id]] = p_out
        top_fl = max(z_cfg["floors"])
        for fl in z_cfg["floors"]:
            dp_fric = pipe_head_loss_m(q_z * 3.6, PIPES["dn50_id_m"], 4.0 + (top_fl - fl) * 3.0, 1.5) * BAR_PER_M
            pressures[fl - 1] = max(0.0, p_out + (z_cfg["ref_z"] - FLOOR_Z[fl - 1]) * BAR_PER_M - dp_fric)

    return pressures, pt, psv_drain_lps
