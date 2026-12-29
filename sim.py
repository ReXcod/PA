"""sim.py — Deterministic 24-hour physics & control simulation aligned with PA-PID-001 (Rev 1).
Models:
- Diurnal residential potable demand (63.0 kL/day/tower, IS 1172 / NBC 2016)
- TK-101 & TK-201 mass balance with separate FT-201 (campus/proof) and FT-202 (T1 inflow)
- PLC-101 local sequence, duty/standby alternation, 15-s flow proof, AUTO/LOCAL/OFF modes
- Independent hardwired SIS interlocks (I-1 to I-5, HS-100/200 E-STOP) with latched manual reset
- Anti-dead-head recirculation (RO-101), PSV-303 fail-open relief, and 200 L booster buffer
- Baseline (Unzoned Fixed-Speed) vs. Controlled (4-Zone VFD) KPI computation."""

import math
import numpy as np
import pandas as pd
from config import (
    DT, N_STEPS, N_TOWERS, N_FLOORS, BAR_PER_M, TOWER_DAILY_KL,
    TK101, TK201, P101, P201, ZONES, PRESSURE_MIN_BAR, PRESSURE_MAX_BAR,
    PRV_PROTECTION, THERMO_LIFT_FLOOR_KWH_KL,
)
from hydraulics import (
    solve_vfd_speed_for_flow, solve_operating_point, transfer_pump_power_kw,
    compute_floor_pressures, unzoned_gravity_profile, system_head_m,
)


def diurnal_demand_lps(hour: float) -> float:
    """Normalized residential diurnal potable demand curve integrating to 63.0 kL/day."""
    # Morning peak ~07:30, mild midday ~13:00, evening peak ~20:00, quiet night 01:00–04:30
    shape = (
        0.18
        + 1.35 * math.exp(-0.5 * ((hour - 7.5) / 1.7) ** 2)
        + 0.42 * math.exp(-0.5 * ((hour - 13.0) / 2.2) ** 2)
        + 1.05 * math.exp(-0.5 * ((hour - 20.0) / 2.0) ** 2)
    )
    return shape


# Pre-compute normalization factor so integral over 24 h equals exactly TOWER_DAILY_KL (63.0 kL)
_HOURS_GRID = np.arange(N_STEPS) * DT / 3600.0
_RAW_CURVE = np.array([diurnal_demand_lps(h) for h in _HOURS_GRID])
_NORM_FACTOR = (TOWER_DAILY_KL * 1000.0) / (np.sum(_RAW_CURVE) * DT)  # L/s scale
DEMAND_CURVE_LPS = _RAW_CURVE * _NORM_FACTOR

# Zone demand shares proportional to floor counts (Z4: 6, Z3: 9, Z2: 10, Z1: 10 -> total 35)
ZONE_SHARES = {z: len(cfg["floors"]) / N_FLOORS for z, cfg in ZONES.items()}


def floor_to_zone(fl: int) -> int:
    for z, cfg in ZONES.items():
        if fl in cfg["floors"]:
            return z
    return 1


def _fmt_time(hour: float) -> str:
    h = int(hour) % 24
    m = int((hour - int(hour)) * 60)
    s = int(round(((hour - int(hour)) * 60 - m) * 60)) % 60
    return f"{h:02d}:{m:02d}:{s:02d}"


def simulate(
    faults: dict,
    pilot: bool = True,
    plc_mode: str = "AUTO",
    leak_floor: int = 5,
    leak_lps: float = 0.5,
    init_tk101_pct: float = 70.0,
    init_tk201_pct: float = 65.0,
    reset_hour: float | None = None,
):
    """Run a 24-hour deterministic simulation at DT=10 s."""
    n_towers_active = 1 if pilot else N_TOWERS
    tk101_cap_l = (TK101["pilot_gross_m3"] if pilot else TK101["campus_gross_m3"]) * 1000.0
    tk201_cap_l = TK201["gross_m3"] * 1000.0

    # Tank states (liters)
    v101 = (init_tk101_pct / 100.0) * tk101_cap_l
    v201 = (init_tk201_pct / 100.0) * tk201_cap_l
    v101_init, v201_init = v101, v201

    # Booster hydro-pneumatic buffer state (0..1 fraction of 60 L usable drawdown)
    buf_frac = 0.80
    p201_running = False
    p201_duty = "A"
    p201_hours = {"A": 0.0, "B": 0.0}
    p201_starts_log = []

    # PLC & Pump states
    xv101_open = True
    xv201_open = False
    p101_running = False
    p101_duty = "A"
    p101_failover_active = False
    p101_start_timer_s = 0.0
    p101_hours = {"A": 0.0, "B": 0.0}
    p101_cmd_count = 0
    p101_proof_ok_count = 0
    p101_proof_checked = False
    p101_starts_log = []
    tk101_lsl_inhibit = False
    power_recovery_delay_s = 0.0
    prev_power_out = False

    # Independent Hardwired SIS Latches (I-1 through I-5)
    sis = {"I-1": False, "I-2": False, "I-3": False, "I-4": False, "I-5": False}
    prev_sis = dict(sis)

    # Counters & Logs
    overflow_101_events = 0
    overflow_201_events = 0
    dryrun_events = 0
    in_ovf_101 = False
    in_ovf_201 = False
    events = []
    alarm_active = set()

    def log_event(hr: float, tag: str, severity: str, msg: str):
        events.append({"time": _fmt_time(hr), "hour": round(hr, 3), "tag": tag, "severity": severity, "event": msg})

    def raise_once(key: str, hr: float, tag: str, severity: str, msg: str):
        if key not in alarm_active:
            alarm_active.add(key)
            log_event(hr, tag, severity, msg)

    def clear_alarm(key: str):
        alarm_active.discard(key)

    # Pre-allocate output arrays
    cols_scalar = {
        "timestamp_s": np.zeros(N_STEPS),
        "hour": _HOURS_GRID.copy(),
        "FT_001_Lps": np.zeros(N_STEPS),
        "LT_101_pct": np.zeros(N_STEPS),
        "TK101_true_pct": np.zeros(N_STEPS),
        "PT_101_bar": np.zeros(N_STEPS),
        "FT_201_Lps": np.zeros(N_STEPS),
        "PT_201_bar": np.zeros(N_STEPS),
        "FT_202_Lps": np.zeros(N_STEPS),
        "JT_101_kW": np.zeros(N_STEPS),
        "JT_201_kW": np.zeros(N_STEPS),
        "P101A_run": np.zeros(N_STEPS, dtype=int),
        "P101B_run": np.zeros(N_STEPS, dtype=int),
        "P101_N": np.zeros(N_STEPS),
        "P101_H_m": np.zeros(N_STEPS),
        "P101_Q_m3h": np.zeros(N_STEPS),
        "P201A_run": np.zeros(N_STEPS, dtype=int),
        "P201B_run": np.zeros(N_STEPS, dtype=int),
        "P201_N": np.zeros(N_STEPS),
        "XV_101_open": np.zeros(N_STEPS, dtype=int),
        "XV_201_open": np.zeros(N_STEPS, dtype=int),
        "LT_201_pct": np.zeros(N_STEPS),
        "TK201_true_pct": np.zeros(N_STEPS),
        "PT_301_bar": np.zeros(N_STEPS),
        "PT_302_bar": np.zeros(N_STEPS),
        "PT_303_bar": np.zeros(N_STEPS),
        "PT_304_bar": np.zeros(N_STEPS),
        "FT_301_Lps": np.zeros(N_STEPS),
        "FT_302_Lps": np.zeros(N_STEPS),
        "FT_303_Lps": np.zeros(N_STEPS),
        "FT_304_Lps": np.zeros(N_STEPS),
        "Demand_true_Lps": np.zeros(N_STEPS),
        "Leak_true_Lps": np.zeros(N_STEPS),
        "Recirc_Lps": np.zeros(N_STEPS),
        "PSV_drain_Lps": np.zeros(N_STEPS),
        "I1_trip": np.zeros(N_STEPS, dtype=int),
        "I2_trip": np.zeros(N_STEPS, dtype=int),
        "I3_trip": np.zeros(N_STEPS, dtype=int),
        "I4_trip": np.zeros(N_STEPS, dtype=int),
        "I5_trip": np.zeros(N_STEPS, dtype=int),
    }
    P_floors = np.zeros((N_STEPS, N_FLOORS))
    P_baseline = np.zeros((N_STEPS, N_FLOORS))

    leak_zone = floor_to_zone(leak_floor)
    prev_reset_done = False

    # --- Main Deterministic Simulation Loop ---
    for k in range(N_STEPS):
        t_s = k * DT
        hr = t_s / 3600.0

        # Active fault flags
        f_leak = ("leak" in faults) and (hr >= faults["leak"])
        f_p101a_fail = ("p101a_fail" in faults) and (hr >= faults["p101a_fail"])
        f_xv201_stuck = ("xv_stuck" in faults) and (hr >= faults["xv_stuck"])
        f_muni_out = ("muni_out" in faults) and (hr >= faults["muni_out"]) and (hr < faults["muni_out"] + 6.0)
        f_muni_overfill = ("muni_overfill" in faults) and (hr >= faults["muni_overfill"])
        f_lt201_freeze = ("lt201_freeze" in faults) and (hr >= faults["lt201_freeze"])
        f_prv303_fail = ("prv303_fail" in faults) and (hr >= faults["prv303_fail"])
        f_estop_tx = ("estop_transfer" in faults) and (hr >= faults["estop_transfer"]) and (hr < faults["estop_transfer"] + 1.0)
        f_estop_bst = ("estop_booster" in faults) and (hr >= faults["estop_booster"]) and (hr < faults["estop_booster"] + 1.0)
        f_power_out = ("power" in faults) and (hr >= faults["power"]) and (hr < faults["power"] + 1.0)

        # Log power outage & staggered restart
        if f_power_out and not prev_power_out:
            log_event(hr, "MCC-101", "CRITICAL", "Power outage: P-101/P-201 stop; XV-101 & XV-201 spring-return fail-closed (SR-FC)")
        if (not f_power_out) and prev_power_out:
            power_recovery_delay_s = 30.0  # 30-s staggered restart delay after grid recovery
            log_event(hr, "PLC-101", "INFO", "Power restored: 30 s staggered restart timer active")
        prev_power_out = f_power_out
        if power_recovery_delay_s > 0.0:
            power_recovery_delay_s = max(0.0, power_recovery_delay_s - DT)

        # True tank levels (%)
        lt101_true = 100.0 * v101 / tk101_cap_l
        lt201_true = 100.0 * v201 / tk201_cap_l

        # Transmitter readings (LT-201 freezes at 35% to force continuous fill & test hardwired I-4!)
        lt101_meas = lt101_true
        lt201_meas = 35.0 if f_lt201_freeze else lt201_true
        if f_lt201_freeze:
            raise_once("lt201_freeze", hr, "LT-201", "ALARM", "LT-201 transmitter frozen at 35.0% (forces continuous refill; LSHH-201 guards)")

        # Tank water elevations & suction pressure PT-101
        tk101_water_z = TK101["base_m"] + (lt101_true / 100.0) * TK101["height_m"]
        tk201_water_z = TK201["base_m"] + (lt201_true / 100.0) * TK201["height_m"]
        pt101_bar = max(0.0, (tk101_water_z - TK101["suction_cl_m"]) * BAR_PER_M)
        if pt101_bar < P101["pt101_pal_bar"]:
            raise_once("pt101_pal", hr, "PT-101", "ALARM", f"Low pump suction head PAL ({pt101_bar:.2f} bar)")
        else:
            clear_alarm("pt101_pal")

        # --- Manual Hardwired SIS Reset (only clears latches whose physical condition has cleared) ---
        if reset_hour is not None and hr >= reset_hour and not prev_reset_done:
            prev_reset_done = True
            cleared = []
            if sis["I-1"] and lt101_true < TK101["lshh_pct"] - 2.0 and not f_muni_overfill:
                sis["I-1"] = False; cleared.append("I-1")
            if sis["I-2"] and lt101_true > TK101["lsll_pct"] + 2.0 and not f_estop_tx:
                sis["I-2"] = False; cleared.append("I-2")
            if sis["I-3"] and not f_xv201_stuck:
                sis["I-3"] = False; cleared.append("I-3")
            if sis["I-4"] and lt201_true < TK201["lshh_pct"] - 2.0:
                sis["I-4"] = False; cleared.append("I-4")
            if sis["I-5"] and lt201_true > TK201["lsll_pct"] + 2.0 and not f_estop_bst:
                sis["I-5"] = False; cleared.append("I-5")
            log_event(hr, "SIS-RESET", "INFO", f"Manual local SIS reset pressed; cleared: {', '.join(cleared) if cleared else 'none (fault still active)'}")

        # --- INDEPENDENT HARDWIRED SIS EVALUATION (I-1, I-2, I-4, I-5; I-3 checked after hydraulics) ---
        if lt101_true >= TK101["lshh_pct"]:
            sis["I-1"] = True
        if lt101_true <= TK101["lsll_pct"] or f_estop_tx:
            sis["I-2"] = True
        if lt201_true >= TK201["lshh_pct"]:
            sis["I-4"] = True
        if lt201_true <= TK201["lsll_pct"] or f_estop_bst:
            sis["I-5"] = True

        # --- MUNICIPAL INLET CONTROL (XV-101 SR-FC) ---
        if f_power_out or sis["I-1"]:
            xv101_open = False  # Spring-return fail-closed on power loss or hardwired I-1
        elif f_muni_overfill:
            # Simulated PLC inlet-control failure forcing XV-101 open until hardwired I-1 trips at 95%
            xv101_open = True
            raise_once("muni_ovf", hr, "XV-101", "ALARM", "Municipal overfill fault: XV-101 commanded open past 90% (LSHH-101 guards at 95%)")
        elif plc_mode == "OFF":
            xv101_open = False
        else:
            if lt101_meas >= TK101["plc_inlet_stop_pct"]:
                xv101_open = False
            elif lt101_meas <= TK101["plc_inlet_start_pct"]:
                xv101_open = True

        muni_cap_lps = TK101["muni_inflow_per_tower_lps"] * n_towers_active
        if f_muni_overfill:
            muni_cap_lps *= 2.8  # Surge inflow to reliably reach 95% and demonstrate I-1
        ft001_lps = 0.0 if (f_muni_out or not xv101_open) else muni_cap_lps

        # --- PLC-101 TRANSFER SEQUENCE (P-101A/B & XV-201 SR-FC) ---
        p101_inhibited = sis["I-2"] or sis["I-3"] or (sis["I-4"] and pilot) or f_power_out or (power_recovery_delay_s > 0.0)

        if plc_mode == "OFF" or p101_inhibited:
            want_transfer = False
        elif plc_mode == "LOCAL":
            # Local manual run respects hardwired SIS (I-2/I-3/I-4) and starts if tank below 85%
            want_transfer = (lt201_true < TK201["refill_stop_pct"]) and (lt101_true > TK101["lsll_pct"])
        else:
            # TK-101 LSL hysteresis permissive (inhibit <= 20%, clear >= 25% -> zero pump chatter)
            if lt101_meas <= TK101["lsl_pct"]:
                tk101_lsl_inhibit = True
            elif lt101_meas >= TK101["lsl_clear_pct"]:
                tk101_lsl_inhibit = False
            # AUTO mode: 40% start / 85% stop band
            if tk101_lsl_inhibit:
                want_transfer = False
            elif not p101_running:
                want_transfer = (lt201_meas <= TK201["refill_start_pct"])
            else:
                want_transfer = (lt201_meas < TK201["refill_stop_pct"])

        # Start transition & duty/standby runtime alternation
        if want_transfer and not p101_running:
            p101_duty = "A" if p101_hours["A"] <= p101_hours["B"] else "B"
            if p101_duty == "A" and f_p101a_fail:
                p101_failover_active = False  # Will attempt P-101A first, fail 15-s proof, then switch to B
            p101_running = True
            p101_start_timer_s = 0.0
            p101_proof_checked = False
            p101_cmd_count += 1
            p101_starts_log.append(hr)
        elif not want_transfer and p101_running:
            p101_running = False
            p101_failover_active = False
            p101_start_timer_s = 0.0

        # XV-201 Valve Position (Spring-Return Fail-Closed)
        if f_power_out or sis["I-4"] or f_xv201_stuck:
            xv201_open = False
        else:
            xv201_open = p101_running

        # --- TRANSFER HYDRAULICS (P-101A/B, FT-201, FT-202, PT-201, RO-101) ---
        static_lift_m = TK201["inlet_m"] - tk101_water_z
        active_pump = "B" if (p101_duty == "A" and p101_failover_active) else p101_duty
        pump_mechanically_failed = (active_pump == "A") and f_p101a_fail

        q_p101_m3h = 0.0
        h_p101_m = 0.0
        n_p101 = 0.0
        ft201_lps = 0.0
        ft202_lps = 0.0
        recirc_lps = 0.0
        pt201_bar = max(0.0, (TK201["inlet_m"] - TK101["suction_cl_m"]) * BAR_PER_M * 0.92)  # static column check head

        if p101_running:
            p101_start_timer_s += DT
            if pump_mechanically_failed:
                # P-101A failed to start -> zero flow -> 15-s FT-201 flow proof triggers failover to P-101B
                n_p101 = 0.0
                pt201_bar = 10.4
                if p101_start_timer_s >= P101["flow_proof_s"]:
                    raise_once("p101a_fail", hr, "FT-201", "ALARM", "P-101A failed 15 s flow proof (<1.5 L/s); auto-failover to standby P-101B")
                    p101_failover_active = True
                    p101_start_timer_s = 0.0
                    p101_proof_checked = False
                    p101_cmd_count += 1
                    p101_starts_log.append(hr)
            elif not xv201_open:
                # Dead-head against stuck-closed XV-201: RO-101 passes min-flow recirc; PT-201 climbs -> I-3 trips!
                n_p101 = 1.00
                recirc_lps = P101["recirc_orifice_lps"]
                q_p101_m3h = recirc_lps * 3.6
                h_p101_m = P101["h0_m"] * (n_p101 ** 2) - P101["k_pump"] * (q_p101_m3h ** 2)
                pt201_bar = h_p101_m * BAR_PER_M
                ft201_lps = 0.0  # Downstream of RO-101 tap
                ft202_lps = 0.0
                if pt201_bar >= P101["pshh201_bar"]:
                    sis["I-3"] = True
                    p101_running = False
            else:
                # Normal VFD flow delivery
                q_target = P101["q_target_pilot_m3h"] if pilot else P101["q_target_campus_m3h"]
                n_p101 = solve_vfd_speed_for_flow(q_target, static_lift_m, n_towers_active)
                q_p101_m3h, h_p101_m = solve_operating_point(n_p101, static_lift_m, n_towers_active)
                ft201_lps = q_p101_m3h / 3.6
                ft202_lps = ft201_lps / n_towers_active  # Tower 1 riser inflow after Towers 2-5 tee
                pt201_bar = h_p101_m * BAR_PER_M
                if not p101_proof_checked and p101_start_timer_s >= P101["flow_proof_s"]:
                    p101_proof_checked = True
                    if ft201_lps >= P101["flow_proof_lps"]:
                        p101_proof_ok_count += 1
                p101_hours[active_pump] += DT / 3600.0

        jt101_kw = transfer_pump_power_kw(q_p101_m3h, h_p101_m, n_p101) if (n_p101 > 0.0) else 0.0

        if pt201_bar >= P101["pt201_ha_bar"]:
            raise_once("pt201_ha", hr, "PT-201", "ALARM", f"Discharge pressure high alarm ({pt201_bar:.2f} bar >= 12.5 bar)")
        else:
            clear_alarm("pt201_ha")

        # --- TOWER 1 DEMAND & PIPE LEAK ---
        base_demand_lps = float(DEMAND_CURVE_LPS[k])
        zone_flows_lps = {z: base_demand_lps * ZONE_SHARES[z] for z in (1, 2, 3, 4)}
        active_leak_lps = leak_lps if f_leak else 0.0
        if f_leak:
            zone_flows_lps[leak_zone] += active_leak_lps

        # --- ZONE 4 BOOSTER (P-201A/B + 200 L HYDRO-PNEUMATIC BUFFER) ---
        q_z4 = zone_flows_lps[4]
        p201_inhibited = sis["I-5"] or f_power_out or (plc_mode == "OFF")

        if p201_inhibited:
            p201_running = False
            buf_frac = max(0.0, buf_frac - (q_z4 * DT) / P201["vessel_usable_l"])
            booster_hdr_bar = P201["pt301_sp_bar"] * buf_frac if buf_frac > 0.01 else 0.0
            n_p201 = 0.0
            jt201_kw = 0.0
        else:
            # Hysteresis buffer prevents short-cycling on low night-time demand
            if not p201_running:
                buf_frac -= (q_z4 * DT) / P201["vessel_usable_l"]
                if buf_frac <= P201["vessel_cut_in_frac"]:
                    p201_running = True
                    p201_duty = "A" if p201_hours["A"] <= p201_hours["B"] else "B"
                    p201_starts_log.append(hr)
            if p201_running:
                q_boost_lps = max(q_z4 + 0.35, 0.45)  # Refill buffer smoothly while meeting demand
                q_boost_lps = min(q_boost_lps, P201["q_bep_m3h"] / 3.6)
                buf_frac += ((q_boost_lps - q_z4) * DT) / P201["vessel_usable_l"]
                if buf_frac >= P201["vessel_cut_out_frac"]:
                    buf_frac = P201["vessel_cut_out_frac"]
                    if q_z4 < 0.08:  # VFD sleep mode only at very low night draw
                        p201_running = False
                n_p201 = min(1.0, 0.45 + 0.55 * (q_boost_lps / (P201["q_bep_m3h"] / 3.6)))
                p_hyd_b = (1000.0 * 9.80665 * (q_boost_lps / 1000.0) * (P201["pt301_sp_bar"] / BAR_PER_M)) / 1000.0
                jt201_kw = min(P201["rated_kw"], max(0.18, p_hyd_b / P201["eta_wire_to_water"]))
                p201_hours[p201_duty] += DT / 3600.0
            else:
                n_p201 = 0.0
                jt201_kw = 0.0
            booster_hdr_bar = P201["pt301_sp_bar"] + 0.12 * (buf_frac - 0.5)

        # --- 35-FLOOR PRESSURE PROFILE & PSV-303 RELIEF ---
        p_fl, pt_z, psv_drain_lps = compute_floor_pressures(
            tk201_water_z, zone_flows_lps, p201_running, booster_hdr_bar, prv303_stuck_open=f_prv303_fail
        )
        P_floors[k] = p_fl
        P_baseline[k] = unzoned_gravity_profile(tk201_water_z)

        if pt_z[301] >= P201["pshh301_bar"]:
            sis["I-5"] = True
        if psv_drain_lps > 0.0:
            raise_once("prv303_psv", hr, "PSV-303", "ALARM",
                       f"PRV-303 stuck open: PT-304 PAH ({pt_z[304]:.2f} bar > 2.0 bar); PSV-303 lifting ({psv_drain_lps:.2f} L/s to drain)")
        else:
            clear_alarm("prv303_psv")

        # Log newly latched SIS events
        sis_desc = {
            "I-1": "LSHH-101 (>=95%): Hardwired trip closed XV-101 (SR-FC)",
            "I-2": "LSLL-101 (<=10%) / HS-100 E-STOP: Hardwired trip stopped P-101A/B",
            "I-3": f"PSHH-201 ({pt201_bar:.1f} bar >= 13.5 bar): Hardwired dead-head trip stopped P-101A/B",
            "I-4": "LSHH-201 (>=95%): Hardwired trip closed XV-201 (SR-FC) & inhibited P-101A/B",
            "I-5": "LSLL-201 (<=10%) / PSHH-301 / HS-200 E-STOP: Hardwired trip stopped P-201A/B",
        }
        for sid in sis:
            if sis[sid] and not prev_sis[sid]:
                log_event(hr, sid, "CRITICAL", sis_desc[sid])
        prev_sis = dict(sis)

        # --- MASS BALANCE UPDATE FOR TK-101 & TK-201 ---
        # Recirculation returns directly to TK-101, so net draw from TK-101 is ft201_lps
        v101_next = v101 + (ft001_lps - ft201_lps) * DT
        total_t1_out_lps = sum(zone_flows_lps.values()) + psv_drain_lps
        v201_next = v201 + (ft202_lps - total_t1_out_lps) * DT

        if v101_next > tk101_cap_l:
            if not in_ovf_101:
                overflow_101_events += 1
                in_ovf_101 = True
                log_event(hr, "TK-101", "CRITICAL", "Confirmed TK-101 overflow")
            v101_next = tk101_cap_l
        else:
            in_ovf_101 = False

        if v201_next > tk201_cap_l:
            if not in_ovf_201:
                overflow_201_events += 1
                in_ovf_201 = True
                log_event(hr, "TK-201", "CRITICAL", "Confirmed TK-201 overflow")
            v201_next = tk201_cap_l
        else:
            in_ovf_201 = False

        if v101_next < 0.0:
            v101_next = 0.0
            if p101_running:
                dryrun_events += 1
        if v201_next < 0.0:
            v201_next = 0.0
            if p201_running:
                dryrun_events += 1

        # Record timestep telemetry
        cols_scalar["timestamp_s"][k] = t_s
        cols_scalar["FT_001_Lps"][k] = ft001_lps
        cols_scalar["LT_101_pct"][k] = lt101_meas
        cols_scalar["TK101_true_pct"][k] = lt101_true
        cols_scalar["PT_101_bar"][k] = pt101_bar
        cols_scalar["FT_201_Lps"][k] = ft201_lps
        cols_scalar["PT_201_bar"][k] = pt201_bar
        cols_scalar["FT_202_Lps"][k] = ft202_lps
        cols_scalar["JT_101_kW"][k] = jt101_kw
        cols_scalar["JT_201_kW"][k] = jt201_kw
        cols_scalar["P101A_run"][k] = 1 if (p101_running and active_pump == "A" and not pump_mechanically_failed) else 0
        cols_scalar["P101B_run"][k] = 1 if (p101_running and active_pump == "B") else 0
        cols_scalar["P101_N"][k] = n_p101
        cols_scalar["P101_H_m"][k] = h_p101_m
        cols_scalar["P101_Q_m3h"][k] = q_p101_m3h
        cols_scalar["P201A_run"][k] = 1 if (p201_running and p201_duty == "A") else 0
        cols_scalar["P201B_run"][k] = 1 if (p201_running and p201_duty == "B") else 0
        cols_scalar["P201_N"][k] = n_p201
        cols_scalar["XV_101_open"][k] = 1 if xv101_open else 0
        cols_scalar["XV_201_open"][k] = 1 if xv201_open else 0
        cols_scalar["LT_201_pct"][k] = lt201_meas
        cols_scalar["TK201_true_pct"][k] = lt201_true
        cols_scalar["PT_301_bar"][k] = pt_z[301]
        cols_scalar["PT_302_bar"][k] = pt_z[302]
        cols_scalar["PT_303_bar"][k] = pt_z[303]
        cols_scalar["PT_304_bar"][k] = pt_z[304]
        cols_scalar["FT_301_Lps"][k] = zone_flows_lps[4]
        cols_scalar["FT_302_Lps"][k] = zone_flows_lps[3]
        cols_scalar["FT_303_Lps"][k] = zone_flows_lps[2]
        cols_scalar["FT_304_Lps"][k] = zone_flows_lps[1]
        cols_scalar["Demand_true_Lps"][k] = base_demand_lps
        cols_scalar["Leak_true_Lps"][k] = active_leak_lps
        cols_scalar["Recirc_Lps"][k] = recirc_lps
        cols_scalar["PSV_drain_Lps"][k] = psv_drain_lps
        cols_scalar["I1_trip"][k] = int(sis["I-1"])
        cols_scalar["I2_trip"][k] = int(sis["I-2"])
        cols_scalar["I3_trip"][k] = int(sis["I-3"])
        cols_scalar["I4_trip"][k] = int(sis["I-4"])
        cols_scalar["I5_trip"][k] = int(sis["I-5"])

        v101, v201 = v101_next, v201_next

    df = pd.DataFrame(cols_scalar)

    # --- MASTER KPI COMPUTATION (Controlled vs. Unzoned Fixed-Speed Baseline) ---
    vol_ft201_kl = np.sum(df["FT_201_Lps"]) * DT / 1000.0
    vol_ft202_kl = np.sum(df["FT_202_Lps"]) * DT / 1000.0
    vol_demand_kl = np.sum(df["Demand_true_Lps"]) * DT / 1000.0
    vol_leak_kl = np.sum(df["Leak_true_Lps"]) * DT / 1000.0
    vol_psv_kl = np.sum(df["PSV_drain_Lps"]) * DT / 1000.0
    dv201_kl = (v201 - v201_init) / 1000.0

    # Accounted use = normal customer demand + logged PSV relief; Unexplained = leak / unaccounted residual
    water_supplied_t1_kl = max(1e-6, vol_ft202_kl - dv201_kl)
    unexplained_kl = max(0.0, water_supplied_t1_kl - vol_demand_kl - vol_psv_kl)
    uwb_pct = 100.0 * unexplained_kl / water_supplied_t1_kl

    kwh_transfer = np.sum(df["JT_101_kW"]) * (DT / 3600.0)
    kwh_booster = np.sum(df["JT_201_kW"]) * (DT / 3600.0)
    sei_transfer = (kwh_transfer / vol_ft201_kl) if vol_ft201_kl >= 0.05 else 0.0
    sei_transfer_str = f"{sei_transfer:.3f} kWh/kL" if vol_ft201_kl >= 0.05 else "N/A (0 kL lifted)"
    sei_total_t1 = (kwh_transfer / n_towers_active + kwh_booster) / max(vol_demand_kl, 1e-6)

    # Baseline fixed-speed transfer energy (throttled at N=1.0 -> lower efficiency & higher head)
    base_h_m = system_head_m(P101["q_target_pilot_m3h"] if pilot else P101["q_target_campus_m3h"], 113.0, n_towers_active) + 18.0
    base_sei_transfer = (base_h_m * 9.80665 / 3600.0) / 0.54  # ~0.67 kWh/kL fixed-speed throttled

    comp_ctrl = 100.0 * np.mean((P_floors >= PRESSURE_MIN_BAR) & (P_floors <= PRESSURE_MAX_BAR))
    comp_base = 100.0 * np.mean((P_baseline >= PRESSURE_MIN_BAR) & (P_baseline <= PRESSURE_MAX_BAR))

    start_rate = 100.0 * p101_proof_ok_count / max(1, p101_cmd_count)
    rt_diff_h = abs(p101_hours["A"] - p101_hours["B"])

    def max_starts_in_1h(starts_list):
        if not starts_list:
            return 0
        arr = np.array(starts_list)
        return int(max(np.sum((arr >= t) & (arr < t + 1.0)) for t in arr))

    peak_starts_p101 = max_starts_in_1h(p101_starts_log)
    peak_starts_p201 = max_starts_in_1h(p201_starts_log)

    kpi_rows = [
        {
            "KPI": "Unexplained Water Balance",
            "Controlled (4-Zone VFD)": f"{uwb_pct:.2f} % ({unexplained_kl:.2f} kL)",
            "Unzoned Fixed-Speed Baseline": "Unmetered",
            "P&ID Source Tags": "FT-202, LT-201, FT-301..304, PSV-303",
            "Target / Guardrail": "< 2.0 % (excludes PSV drain)",
        },
        {
            "KPI": "Transfer Energy Intensity",
            "Controlled (4-Zone VFD)": sei_transfer_str,
            "Unzoned Fixed-Speed Baseline": f"{base_sei_transfer:.3f} kWh/kL",
            "P&ID Source Tags": "JT-101, FT-201",
            "Target / Guardrail": f"Floor: {THERMO_LIFT_FLOOR_KWH_KL:.3f} kWh/kL (113 m lift)",
        },
        {
            "KPI": "Total Building Energy Intensity",
            "Controlled (4-Zone VFD)": f"{sei_total_t1:.3f} kWh/kL",
            "Unzoned Fixed-Speed Baseline": f"{base_sei_transfer:.3f} kWh/kL (Fl 30–35 starved)",
            "P&ID Source Tags": "JT-101, JT-201, FT-202",
            "Target / Guardrail": "Includes Zone 4 VFD booster",
        },
        {
            "KPI": "35-Floor Pressure Compliance (1.3–4.0 bar)",
            "Controlled (4-Zone VFD)": f"{comp_ctrl:.1f} % ({P_floors.min():.2f}–{P_floors.max():.2f} bar)",
            "Unzoned Fixed-Speed Baseline": f"{comp_base:.1f} % ({P_baseline.min():.2f}–{P_baseline.max():.2f} bar)",
            "P&ID Source Tags": "PT-301..304 + 35-floor model",
            "Target / Guardrail": ">= 99 % normal; < 5.2 bar on PRV fault",
        },
        {
            "KPI": "Pump Successful-Start Rate",
            "Controlled (4-Zone VFD)": f"{start_rate:.1f} % ({p101_proof_ok_count}/{p101_cmd_count})",
            "Unzoned Fixed-Speed Baseline": "No flow-proof check",
            "P&ID Source Tags": "PLC-101, FT-201 (>=1.5 L/s in 15 s)",
            "Target / Guardrail": "Auto-failover to standby on fail",
        },
        {
            "KPI": "Tank Overflow & Dry-Run Events",
            "Controlled (4-Zone VFD)": f"{overflow_101_events + overflow_201_events} ovf / {dryrun_events} dry",
            "Unzoned Fixed-Speed Baseline": "Vulnerable on sensor freeze",
            "P&ID Source Tags": "LSHH/LSLL-101 & 201 (I-1, I-2, I-4, I-5)",
            "Target / Guardrail": "Strict 0 (hardwired SIS)",
        },
        {
            "KPI": "Duty / Standby Runtime Balance (P-101A/B)",
            "Controlled (4-Zone VFD)": f"A: {p101_hours['A']:.2f} h | B: {p101_hours['B']:.2f} h (Δ {rt_diff_h:.2f} h)",
            "Unzoned Fixed-Speed Baseline": "Manual changeover only",
            "P&ID Source Tags": "PLC-101 VFD RUN totalizers",
            "Target / Guardrail": "Balanced alternation; skip faulted pump",
        },
        {
            "KPI": "Motor Short-Cycling Index (Peak Starts/h)",
            "Controlled (4-Zone VFD)": f"P-101: {peak_starts_p101}/h | P-201: {peak_starts_p201}/h",
            "Unzoned Fixed-Speed Baseline": "High cycling without buffer",
            "P&ID Source Tags": "PLC-101 VFD RUN + 200 L buffer",
            "Target / Guardrail": f"<= {P101['max_starts_per_hr']} starts/h for 22 kW P-101A/B",
        },
    ]

    summary = {
        "uwb_pct": uwb_pct,
        "sei_transfer": sei_transfer,
        "sei_total_t1": sei_total_t1,
        "comp_ctrl": comp_ctrl,
        "comp_base": comp_base,
        "p_min": float(P_floors.min()),
        "p_max": float(P_floors.max()),
        "overflow_total": overflow_101_events + overflow_201_events,
        "dryrun_total": dryrun_events,
        "peak_starts_p101": peak_starts_p101,
        "peak_starts_p201": peak_starts_p201,
        "vol_demand_kl": vol_demand_kl,
        "vol_psv_kl": vol_psv_kl,
        "vol_leak_kl": vol_leak_kl,
    }

    ev_df = pd.DataFrame(events) if events else pd.DataFrame(columns=["time", "hour", "tag", "severity", "event"])
    return {
        "df": df,
        "P": P_floors,
        "P_base": P_baseline,
        "kpis": pd.DataFrame(kpi_rows),
        "summary": summary,
        "events": ev_df,
        "pilot": pilot,
        "n_towers_active": n_towers_active,
    }
