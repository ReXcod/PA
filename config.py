"""config.py — Single source of truth for Tower 1 (35-storey) Water Supply Digital Twin.
All elevations, tank geometries, pump curves, PRV/PSV setpoints, and hardwired SIS
interlock thresholds are aligned 1:1 with P&ID PA-PID-001 (Rev 1) and IS 1172 / NBC 2016."""

# --- Physical Constants ---
RHO = 1000.0            # kg/m^3 (water density)
G = 9.80665             # m/s^2
BAR_PER_M = RHO * G / 1e5   # 0.0980665 bar/m
NU = 1.004e-6           # m^2/s (kinematic viscosity of water at 20 C)

# --- Simulation Time Grid ---
DT = 10.0               # s (10-second timestep preserves 15-s flow-proof & PSV/PSHH transients)
SIM_HOURS = 24.0
N_STEPS = int(SIM_HOURS * 3600.0 / DT)

# --- Campus & Tower Architecture (IS 1172 / NBC 2016) ---
N_TOWERS = 5
N_FLOORS = 35
FLATS_PER_FLOOR = 4
OCCUPANTS_PER_FLAT = 5
LPCD_POTABLE = 90.0     # Domestic potable only (45 LPCD flushing & fire water segregated)
TOWER_DAILY_KL = (N_FLOORS * FLATS_PER_FLOOR * OCCUPANTS_PER_FLAT * LPCD_POTABLE) / 1000.0  # 63.0 kL/day

FLOOR_HEIGHT_M = 3.0
# Floor fixture elevations: Fl 1 = +1.5 m ... Fl 35 = +103.5 m
FLOOR_Z = [FLOOR_HEIGHT_M * (f - 1) + 1.5 for f in range(1, N_FLOORS + 1)]

# --- Storage Tanks ---
TK101 = {
    "tag": "TK-101",
    "campus_gross_m3": 350.0,
    "campus_usable_m3": 315.0,
    "pilot_gross_m3": 70.0,      # 1-tower proportional share (350 / 5)
    "pilot_usable_m3": 63.0,     # 1-tower proportional share (315 / 5)
    "base_m": -3.5,              # Tank floor elevation
    "suction_cl_m": -3.0,        # Pump suction centerline
    "height_m": 4.0,             # 0% = -3.5 m, 100% = +0.5 m
    "lsl_pct": 20.0,             # PLC low-level inhibit
    "lsl_clear_pct": 25.0,       # PLC hysteresis clear (prevents chatter)
    "lsll_pct": 10.0,            # Hardwired I-2 trip
    "plc_inlet_stop_pct": 90.0,  # PLC normal XV-101 close
    "plc_inlet_start_pct": 78.0, # PLC normal XV-101 reopen
    "lshh_pct": 95.0,            # Hardwired I-1 trip (closes XV-101 SR-FC)
    "muni_inflow_per_tower_lps": 1.15,  # Treated municipal supply capacity per tower
}

TK201 = {
    "tag": "TK-201",
    "gross_m3": 36.0,
    "usable_m3": 31.5,
    "base_m": 107.0,
    "lwl_m": 107.5,
    "hwl_m": 109.5,
    "inlet_m": 110.0,
    "height_m": 3.0,             # 0% = +107.0 m, 100% = +110.0 m
    "refill_start_pct": 40.0,    # PLC LT-201 start band
    "refill_stop_pct": 85.0,     # PLC LT-201 stop band
    "lsll_pct": 10.0,            # Hardwired I-5 booster dry-run trip
    "lshh_pct": 95.0,            # Hardwired I-4 roof overfill trip (XV-201 + P-101 inhibit)
}

STATIC_LIFT_DESIGN_M = TK201["inlet_m"] - TK101["suction_cl_m"]  # 113.0 m
THERMO_LIFT_FLOOR_KWH_KL = (RHO * G * STATIC_LIFT_DESIGN_M) / 3.6e6  # 0.3078 kWh/kL

# --- Transfer Pump Skid (P-101A/B — 22 kW IE3 VFD) ---
P101 = {
    "rated_kw": 22.0,
    "q_bep_m3h": 36.0,           # 10.0 L/s campus rated flow
    "h_bep_m": 116.4,            # Design TDH at BEP
    "h0_m": 145.0,               # Shutoff head at N=1.0 (14.22 bar -> exceeds 13.5 bar PSHH-201 on dead-head)
    "k_pump": (145.0 - 116.4) / (36.0 ** 2),  # 0.022068 m/(m3/h)^2
    "mcsf_m3h": 6.0,             # Minimum Continuous Stable Flow
    "runout_m3h": 46.0,          # Max safe runout flow
    "eta_peak": 0.78,            # Hydraulic efficiency at BEP
    "eta_motor_vfd": 0.90,       # IE3 motor + VFD combined efficiency
    "q_target_pilot_m3h": 18.0,  # 5.0 L/s single-tower pilot transfer target
    "q_target_campus_m3h": 36.0, # 10.0 L/s 5-tower campus transfer target
    "flow_proof_lps": 1.5,       # FT-201 flow proof threshold
    "flow_proof_s": 15.0,        # FT-201 proof window
    "pt201_ha_bar": 12.5,        # High pressure alarm
    "pshh201_bar": 13.5,         # Hardwired I-3 dead-head trip
    "pt101_pal_bar": 0.05,       # Low suction pressure alarm
    "recirc_orifice_lps": 0.85,  # 25-PW-102 / RO-101 min-flow recirculation back to TK-101
    "max_starts_per_hr": 6,      # Motor thermal short-cycling limit
}

# --- Piping Specs (Darcy-Weisbach) ---
PIPES = {
    "dn100_id_m": 0.100,         # 100-PW-101 campus discharge manifold
    "dn100_len_m": 45.0,
    "dn100_k_minor": 4.5,
    "dn80_id_m": 0.080,          # 80-PW-201 Tower 1 vertical riser (+110.0 m)
    "dn80_len_m": 125.0,
    "dn80_k_minor": 6.0,
    "dn50_id_m": 0.050,          # Zone headers & downcomer branches
    "roughness_m": 4.5e-5,       # Commercial steel / GI pipe roughness
}

# --- Zone 4 Booster Skid (P-201A/B — 1.5 kW VFD + 200 L Hydro-Pneumatic Buffer) ---
P201 = {
    "rated_kw": 1.5,
    "q_bep_m3h": 7.2,            # 2.0 L/s
    "h_bep_m": 18.0,
    "pt301_sp_bar": 1.50,        # Roof header PID setpoint at +107.0 m
    "pshh301_bar": 2.50,         # Hardwired I-5 overpressure trip
    "eta_wire_to_water": 0.62,
    "vessel_usable_l": 100.0,    # Usable drawdown of 300 L diaphragm buffer (prevents night short-cycling)
    "vessel_cut_in_frac": 0.25,  # Start booster when buffer drops to 25%
    "vessel_cut_out_frac": 0.95, # Stop booster when buffer refills to 95%
}

# --- 4-Zone Pressure Architecture (All 35 floors target 1.30–4.00 bar) ---
PRESSURE_MIN_BAR = 1.30
PRESSURE_MAX_BAR = 4.00

ZONES = {
    4: {"name": "Zone 4 (Boosted)",   "floors": list(range(30, 36)), "sp_bar": 1.50, "ref_z": TK201["base_m"], "prv_tag": "P-201A/B"},
    3: {"name": "Zone 3 (PRV-301A/B)", "floors": list(range(21, 30)), "sp_bar": 1.50, "ref_z": FLOOR_Z[28],    "prv_tag": "PRV-301A/B"},
    2: {"name": "Zone 2 (PRV-302A/B)", "floors": list(range(11, 21)), "sp_bar": 1.34, "ref_z": FLOOR_Z[19],    "prv_tag": "PRV-302A/B"},
    1: {"name": "Zone 1 (PRV-303)",    "floors": list(range(1, 11)),  "sp_bar": 1.34, "ref_z": FLOOR_Z[9],     "prv_tag": "PRV-303 (2-stg)"},
}

# Outlet-header PRV protection (parameterized so Fl 1 stays safely under ~5.2 bar on fail-open)
PRV_PROTECTION = {
    "pah_bar": 2.00,             # High pressure alarm on PT-302..304 (normal outlet 1.30–1.50 bar)
    "psv_set_bar": 2.50,         # Relief valve PSV-301..303 set pressure at PRV outlet header
    "psv_full_open_bar": 2.65,   # Overpressure accumulation at full relief
    "psv_max_drain_lps": 2.40,   # Relief discharge capacity to drain
}
