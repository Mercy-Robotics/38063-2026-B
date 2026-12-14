"""S3: the 16T against the 18T roller pulley (pulley R) on Queen Bee's shooter, calculated (2026-12-12).

Run:  python s3_pulley.py            (pure Python 3, no packages; writes s3_pulley.json next to this file)
      python s3_pulley.py --cad      (also re-runs the read-only whole-robot clash check; needs the CAD .venv)

Sources (read only): proposal/h/spec-shooter.md (sections 3, 4, 6, 10, 11), cad/assemblies/shooter.py (pulley_R,
belt_2, ROLLER_XZ, J_XZ, P16_FLANGE), code/docs/design/SHOT-PHYSICS.md (sections 4, 5, 9.4, 7.5).
Every input below carries its source; [est] marks estimates.

Models: FRC 449's dual-wheel no-slip launch (SHOT-PHYSICS 5.2) for the dip; the reduced launch model (5.3) with one
slip factor per piece, kept equal for both pulleys (eta0 = slip x ideal exit ratio), for the wheel speed a shot
needs; a linear DC-motor curve for spin-up and recovery; a 2-D RK4 flight (drag, buoyancy, Magnus with the baseball
CL(S) fit times clScale, SHOT-PHYSICS 4.4 and 6.1) for the landing sensitivities.
"""
from __future__ import annotations

import json
import math
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent

# ---------------------------------------------------------------------------------------------- inputs
R1, R2 = 0.036, 0.024                 # main Gecko 72 mm, top roller Gecko 48 mm (spec 2; SHOT-PHYSICS 3)
G1, G2, K_T, J1_T, J2_T = 36, 40, 24, 24, 24   # MOD 0.8 gears, belt 1 24T:24T, belt 2 driver on J (spec 4)
PITCH = 5.0                           # HTD5
C_BELT2 = 64.69                       # mm, J to roller = the float-arm length (spec 3.1); fixed by the arm
STOCK_BELT2_T = 46                    # belt 2 as built (shooter.py belt_2, "230-5M-9")
FLANGE = {16: 27.96, 18: 31.1}        # mm; 16T from the vendor STEP (shooter.py P16_FLANGE); 18T [est]
PULLEY_G = {16: 21.0, 18: 24.0}       # g; 16T goBILDA page (21, retailers 28); 18T [est, VERIFY]
BELT_G_PER_MM = 0.040                 # HTD 5M 9 mm belt [est]
MOTOR_FREE_RPM, MOTOR_STALL_NM = 6000.0, 0.144   # goBILDA 5203 1:1 (spec 6)
MOTOR_TO_MAIN = 16.0 / 24.0           # HTD5 16T:24T motor belt (SHOT-PHYSICS 5.1; shooter.py motor_belt)
DRAG_NM = 0.015                       # main-shaft drag (spec 6) [est]
IW_16 = 3.3e-4                        # kg m^2 on the main shaft with the 16:24 belt (SHOT-PHYSICS 5.1) [est]
I_ROLLER_REFLECTED_16 = 0.40e-4       # roller part of Iw at 1.35^2 (spec 6) [est]
COUNTS_PER_MAIN_TURN = 42             # 28 per motor turn x 1.5 (SHOT-PHYSICS 5.4)
WINDOW_S = 0.100                      # velocity window used in the spec's resolution figures
V_FEED = 3.9                          # m/s into the pinch, lift down (SHOT-PHYSICS 5.1)
SOLVER_CEIL = 0.90                    # omegaMaxAvail = 0.90 omegaFree (Vbatt / 12) (SHOT-PHYSICS 5.4)
BOOST_BAND = 0.01                     # WHEEL_BOOST_BAND_REL (SHOT-PHYSICS 5.4)
IDLE_RPM = 1500.0                     # idle with a ball on board (spec 6)
G0, RHO, CD = 9.80665, 1.204, 0.50
BALLS = {  # SHOT-PHYSICS 4.2: diameter m, mass kg, inertia factor, eta0 with the 16T (5.3)
    "POLLEN": dict(d=0.0711, m=0.025, ifac=0.635, eta0_16=0.80),
    "NECTAR": dict(d=0.0914, m=0.043, ifac=0.641, eta0_16=0.77),
}
HIVE = [  # SHOT-PHYSICS 9.4 minimum-speed shots (POLLEN, lift down): range in, V m/s, elevation deg
    (40, 5.12, 67.5), (60, 5.55, 61.5), (80, 6.01, 58.0), (100, 6.47, 55.0), (120, 6.93, 53.5), (140, 7.37, 52.1)]
PIN_R, PIN_DZ, PIN_TH = 3.556, 1.065, 52.1   # the pinned 140 in test shot (SHOT-PHYSICS 4.3; dz synthetic)
LOB_RPM_16 = (1000.0, 1224.0)         # the lob's main rpm with the 16T (spec 11: hood 75 and 80, raised, eta 0.80)
LOB = [(75.0, 3.01), (80.0, 3.50), (80.0, 3.69)]   # (elevation deg, exit m/s): spec 11 pose A hood 75, pose B, pose A


def g_ratio(n_r):
    """Roller rpm over main rpm: (36/40) x (24/24) x (24/N_R)."""
    return (G1 / G2) * (K_T / J1_T) * (J2_T / n_r)


def ideal_exit_ratio(G):
    return (R1 + G * R2) / (2 * R1)


def spin_ratio(G):
    return (R1 - G * R2) / (R1 + G * R2)


def rpm(w):
    return w * 60 / (2 * math.pi)


def rad(r):
    return r * 2 * math.pi / 60


# ---------------------------------------------------------------------------------------------- motor
W_FREE_MAIN = rad(MOTOR_FREE_RPM) * MOTOR_TO_MAIN          # rad/s at 12 V
T_STALL_MAIN = MOTOR_STALL_NM / MOTOR_TO_MAIN               # N m at 12 V


def iw(n_r):
    i_own = I_ROLLER_REFLECTED_16 / g_ratio(16) ** 2
    return IW_16 - I_ROLLER_REFLECTED_16 + i_own * g_ratio(n_r) ** 2


def w_ss(volts=12.0):
    """Full-power steady main speed with the drag."""
    return W_FREE_MAIN * (volts / 12) * (1 - DRAG_NM / (T_STALL_MAIN * volts / 12))


def tau_motor(J):
    return J * W_FREE_MAIN / T_STALL_MAIN                     # s (independent of volts in the linear model)


def t_full_power(J, w0, w1, volts=12.0):
    ws = w_ss(volts)
    if w1 >= ws:
        return math.inf
    return tau_motor(J) * math.log((ws - w0) / (ws - w1))


def volts_to_hold(w):
    return 12.0 * (w / W_FREE_MAIN + DRAG_NM / T_STALL_MAIN)


# ---------------------------------------------------------------------------------------------- launch
def frc449(J, G, wi, ball, v_i=V_FEED, wbi=0.0):
    """Post-contact main speed, exit speed, and spin (no slip), SHOT-PHYSICS 5.2."""
    rb = ball["d"] / 2
    ib = ball["ifac"] * ball["m"] * rb ** 2
    a, b = R1 - G * R2, R1 + G * R2
    wf = (4 * J * wi + 2 * a * (ib / rb) * wbi + 2 * b * ball["m"] * v_i) / (
        4 * J + a * a * ib / rb ** 2 + b * b * ball["m"])
    return wf, wf * b / 2, wf * a / (2 * rb)


def slip(ball):
    return ball["eta0_16"] / ideal_exit_ratio(g_ratio(16))


def eta0(ball, n_r):
    return slip(ball) * ideal_exit_ratio(g_ratio(n_r))


# ---------------------------------------------------------------------------------------------- flight (2-D, RK4)
def cl_of_s(s, scale):
    return scale * (1.5 * s if s < 0.1 else 0.09 + 0.6 * s)


def fly(ball, v0, th_deg, wb, cl_scale, stop, h=0.0005):
    """Integrate from (0, 0). stop(x, z, vx, vz) -> True ends the run (state interpolated linearly to it)."""
    rb = ball["d"] / 2
    area = math.pi * rb * rb
    k = RHO * area / (2 * ball["m"])
    g_eff = G0 * (1 - RHO * (4 / 3) * math.pi * rb ** 3 / ball["m"])

    def f(s):
        x, z, vx, vz = s
        sp = math.hypot(vx, vz)
        cl = cl_of_s(rb * abs(wb) / sp, cl_scale) if sp > 0 else 0.0
        ax = -k * CD * sp * vx + k * cl * sp * (-vz)
        az = -g_eff - k * CD * sp * vz + k * cl * sp * vx
        return (vx, vz, ax, az)

    th = math.radians(th_deg)
    s = (0.0, 0.0, v0 * math.cos(th), v0 * math.sin(th))
    t = 0.0
    while t < 3.0:
        k1 = f(s)
        k2 = f(tuple(si + h / 2 * ki for si, ki in zip(s, k1)))
        k3 = f(tuple(si + h / 2 * ki for si, ki in zip(s, k2)))
        k4 = f(tuple(si + h * ki for si, ki in zip(s, k3)))
        n = tuple(si + h / 6 * (a + 2 * b + 2 * c + d) for si, a, b, c, d in zip(s, k1, k2, k3, k4))
        r = stop(s, n)
        if r is not None:
            return r, t + h
        s, t = n, t + h
    raise RuntimeError("no stop")


def z_at_x(ball, v0, th, wb, cl, xr):
    def stop(s, n):
        if s[0] < xr <= n[0]:
            u = (xr - s[0]) / (n[0] - s[0])
            return s[1] + u * (n[1] - s[1])
        return None
    return fly(ball, v0, th, wb, cl, stop)


def x_at_z_down(ball, v0, th, wb, cl, zt=0.0):
    def stop(s, n):
        if n[3] < 0 and s[1] >= zt > n[1]:
            u = (s[1] - zt) / (s[1] - n[1])
            return s[0] + u * (n[0] - s[0])
        return None
    return fly(ball, v0, th, wb, cl, stop)


def solve_v(ball, th, G, cl, xr, dz):
    """Exit speed that puts the ball through (xr, dz) at elevation th, with this pulley's spin ratio."""
    S = spin_ratio(G)
    lo, hi = 3.0, 12.0
    for _ in range(60):
        v = (lo + hi) / 2
        z, _ = z_at_x(ball, v, th, S * v / (ball["d"] / 2), cl, xr)
        lo, hi = (v, hi) if z < dz else (lo, v)
    return (lo + hi) / 2


# ---------------------------------------------------------------------------------------------- the comparison
def option(n_r):
    G = g_ratio(n_r)
    J = iw(n_r)
    out = dict(pulley=f"{n_r}T", roller_to_main=round(G, 4), surface_ratio=round(G * R2 / R1, 4),
               ideal_exit_ratio=round(ideal_exit_ratio(G), 4), spin_ratio_S=round(spin_ratio(G), 4),
               spin_sign_margin_mm=round((R1 - G * R2) * 1000, 2),
               iw_kg_m2=round(J, 7), motor_tau_s=round(tau_motor(J), 3))
    # eta0 and the wheel speed each shot needs
    out["eta0"] = {p: round(eta0(b, n_r), 4) for p, b in BALLS.items()}
    hive = []
    for rng, v, th in HIVE:
        row = dict(range_in=rng, exit_mps=v, elev_deg=th)
        for p, b in BALLS.items():
            wm = v / (eta0(b, n_r) * R1)
            wb = slip(b) * wm * (R1 - G * R2) / b["d"]
            row[p] = dict(main_rpm=round(rpm(wm)), motor_rpm=round(rpm(wm) / MOTOR_TO_MAIN),
                          backspin_rad_s=round(wb, 1), spin_ratio=round(wb * b["d"] / 2 / v, 4))
        hive.append(row)
    out["hive"] = hive
    lob = []
    for rpm16 in LOB_RPM_16:
        m = rpm16 * ideal_exit_ratio(g_ratio(16)) / ideal_exit_ratio(G)
        v = rad(rpm16) * R1 * 0.80
        nb = BALLS["NECTAR"]
        wb = 0.80 / ideal_exit_ratio(g_ratio(16)) * rad(m) * (R1 - G * R2) / nb["d"]
        cps = m / 60 * COUNTS_PER_MAIN_TURN
        lob.append(dict(main_rpm_16T_basis=rpm16, main_rpm=round(m), exit_mps=round(v, 2), backspin_rad_s=round(wb, 1),
                        counts_per_s=round(cps), pct_per_count_100ms=round(100 / (cps * WINDOW_S), 2)))
    out["lob"] = lob
    # the longest shot (140 in) at 12.0 V: rpm, headroom, spin-up, dip, recovery
    far = {}
    for p, b in BALLS.items():
        wm = HIVE[-1][1] / (eta0(b, n_r) * R1)
        wf, vx, _ = frc449(J, G, wm, b)
        ke = 0.5 * b["m"] * HIVE[-1][1] ** 2
        e0 = 0.5 * J * wm * wm
        wf_pess = math.sqrt(max(0.0, wm * wm - 2 * (2 * ke) / J))
        far[p] = dict(
            main_rpm=round(rpm(wm)), motor_rpm=round(rpm(wm) / MOTOR_TO_MAIN),
            pct_of_free_12V=round(100 * wm / W_FREE_MAIN, 1),
            volts_to_hold=round(volts_to_hold(wm), 2), headroom_V=round(12.0 - volts_to_hold(wm), 2),
            pct_of_solver_ceiling=round(100 * wm / (SOLVER_CEIL * W_FREE_MAIN), 1),
            battery_V_at_ceiling=round(12.0 * wm / (SOLVER_CEIL * W_FREE_MAIN), 2),
            stored_J=round(e0, 2),
            spinup_from_rest_s=round(t_full_power(J, 0.0, wm), 3),
            spinup_from_idle_s=round(t_full_power(J, rad(IDLE_RPM), wm), 3),
            dip_pct_449=round(100 * (1 - wf / wm), 2), dip_pct_pessimistic=round(100 * (1 - wf_pess / wm), 2),
            recover_to_1pct_ms_449=round(1000 * max(0.0, t_full_power(J, wf, (1 - BOOST_BAND) * wm)), 1),
            recover_to_1pct_ms_pess=round(1000 * max(0.0, t_full_power(J, wf_pess, (1 - BOOST_BAND) * wm)), 1),
            ideal_fed_exit_ratio=round(vx / (wm * R1), 4),
            counts_per_s=round(rpm(wm) / 60 * COUNTS_PER_MAIN_TURN),
            pct_per_count_100ms=round(100 / (rpm(wm) / 60 * COUNTS_PER_MAIN_TURN * WINDOW_S), 2))
    out["far_140in_12V"] = far
    out["lob_spinup_from_rest_s"] = [round(t_full_power(J, 0.0, rad(l["main_rpm"])), 3) for l in lob]
    # landing sensitivities, 140 in POLLEN (z at the CELL plane, cm) and the lob (NECTAR, along-track mm)
    P, N = BALLS["POLLEN"], BALLS["NECTAR"]
    S = spin_ratio(G)
    sens = {}
    for cl in (0.0, 1.0):
        v = solve_v(P, PIN_TH, G, cl, PIN_R, PIN_DZ)
        wb = S * v / (P["d"] / 2)
        z0, tf = z_at_x(P, v, PIN_TH, wb, cl, PIN_R)

        def dz(v2, wb2):
            return 100 * (z_at_x(P, v2, PIN_TH, wb2, cl, PIN_R)[0] - z0)
        a, b2 = R1 - G * R2, R1 + G * R2
        roller = (1.0 + 0.01 * G * R2 / b2, (R1 - 1.01 * G * R2) / a)      # exit factor, spin factor
        squish = ((b2 - 0.0005) / b2, (a - 0.0005) / a)                    # 0.5 mm less main contact radius
        sens[f"clScale_{cl:g}"] = dict(
            exit_mps=round(v, 4), backspin_rad_s=round(wb, 1), flight_s=round(tf, 3),
            revs_in_flight=round(wb * tf / (2 * math.pi), 2),
            cm_per_1pct_wheel=round(dz(1.01 * v, 1.01 * wb), 2),
            cm_per_1pct_roller_only=round(dz(v * roller[0], wb * roller[1]), 2),
            cm_per_1pct_roller_spin_part=round(dz(v, wb * roller[1]), 3),
            cm_per_0p5mm_main_radius=round(dz(v * squish[0], wb * squish[1]), 2),
            cm_per_0p5mm_spin_part=round(dz(v, wb * squish[1]), 3),
            cm_lift_on_vs_off=round(100 * (z_at_x(P, v, PIN_TH, wb, cl + 1.0, PIN_R)[0] - z0), 2))
    out["hive_140in_sensitivity"] = sens
    lobs = []
    for th, v in LOB:
        wb = S * v / (N["d"] / 2)
        x0, tf = x_at_z_down(N, v, th, wb, 0.0)
        lobs.append(dict(elev_deg=th, exit_mps=v, range_mm=round(1000 * x0, 1),
                         mm_per_1pct_wheel=round(1000 * (x_at_z_down(N, 1.01 * v, th, 1.01 * wb, 0.0)[0] - x0), 2),
                         mm_lift_baseball=round(1000 * (x_at_z_down(N, v, th, wb, 1.0)[0] - x0), 2),
                         revs_in_flight=round(wb * tf / (2 * math.pi), 2)))
    out["lob_sensitivity"] = lobs
    # belt 2 and mass
    rp = lambda n: n * PITCH / (2 * math.pi)
    def blen(C, n1, n2):
        d = rp(n1) - rp(n2)
        return 2 * math.sqrt(C * C - d * d) + math.pi * (rp(n1) + rp(n2)) + 2 * d * math.asin(d / C)
    need = blen(C_BELT2, J2_T, n_r)
    teeth = round(need / PITCH)
    lo, hi = 40.0, 90.0
    for _ in range(80):
        c = (lo + hi) / 2
        lo, hi = (c, hi) if blen(c, J2_T, n_r) < teeth * PITCH else (lo, c)
    t_roller = 0.30                                                       # N m (spec 4)
    out["belt2"] = dict(pitch_length_needed_mm=round(need, 2), belt_teeth=teeth, belt_mm=teeth * PITCH,
                        fits_stock_46T=abs(need - STOCK_BELT2_T * PITCH) < 0.5,
                        center_for_that_belt_mm=round((lo + hi) / 2, 3),
                        center_error_mm=round((lo + hi) / 2 - C_BELT2, 3),
                        pulley_pitch_d_mm=round(2 * rp(n_r), 2), tooth_od_mm=round(2 * rp(n_r) - 2 * 0.5715, 2),
                        flange_d_mm=FLANGE[n_r], belt_tension_N=round(t_roller / (rp(n_r) / 1000), 1),
                        j_torque_Nm=round(t_roller / (rp(n_r) / 1000) * rp(J2_T) / 1000, 3))
    out["mass_g"] = dict(pulley_R=PULLEY_G[n_r], belt_2=round(teeth * PITCH * BELT_G_PER_MM, 1),
                         total=round(PULLEY_G[n_r] + teeth * PITCH * BELT_G_PER_MM, 1))
    return out


# Read-only whole-robot clash check (2026-12-12, cad/.venv, robot_layout.build_items at 10 poses: stowed, hood 62.5,
# hood 45, deployed, turret -200 at start, raised turret +/-200 at hood 45, and hood 80/62.5/45 at float 27). The
# 18T pulley was built with shooter_parts.pulley_y (flange 31.1 [est]) and belt 2 with gobilda.timing_belt 47T, on
# pulley_R's own transform; every other part within 8 mm was measured. Re-run with --cad.
CAD_CHECK = dict(
    poses=10, parts_within_8mm=["side_plate_R", "hood_arm_R", "float_stop_block", "float_spring_R",
                                "hood_axon_bracket", "hood_pinion"],
    min_clearance_mm={"pulley_R to side_plate_R": {"16T": 2.0, "18T": 2.0},
                      "pulley_R to side_plate_R at hood 62.5, float 27": {"16T": 4.61, "18T": 3.27},
                      "belt_2 to hood_pinion (stowed)": {"16T": 7.98, "18T": 7.43},
                      "belt_2 to side_plate_R, hood_arm_R": {"16T": 3.0, "18T": 3.0},
                      "belt_2 to float_stop_block, float_spring_R": {"16T": 7.0, "18T": 7.0},
                      "belt_2 to hood_axon_bracket": {"16T": 7.2, "18T": 7.2}},
    swept_radius_mm={"belt_2 max (J end sets it)": {"16T": 122.39, "18T": 122.38},
                     "pulley_R max": {"16T": 112.73, "18T": 113.95}},
    top_z_mm={"belt_2 deployed": {"16T": 670.09, "18T": 671.68}},
    verdict="no new contact; nothing under 2.0 mm; swept radius and height limits unchanged")


def cad_check():
    """Re-run the check above (read only; builds the robot in memory, writes nothing in cad/)."""
    import subprocess
    venv = HERE.parents[3] / ".venv" / "Scripts" / "python.exe"
    code = r'''
import sys, json
CAD = sys.argv[1]; sys.path[:0] = [CAD, CAD + "/assemblies"]
import cadquery as cq, robot_layout as rl, shooter as sh, shooter_parts as sp
from lib import gobilda as gb
from lib.core import to_trsf
from OCP.TopLoc import TopLoc_Location
from OCP.BRepExtrema import BRepExtrema_DistShapeShape
alt = {"pulley_R": sp.pulley_y(*sh.ROLLER_XZ, 18, -sh.BELT_Y, 31.1, sh.PULLEY_W),
       "belt_2": gb.timing_belt("HTD5", 47, 9.0, sp.J_XZ, 24, sh.ROLLER_XZ, 18, -sh.BELT_Y).shape}
P = rl.poses(); out = {}
poses = [P[n] for n in ("stowed", "stowed_hood_62", "stowed_hood_45", "deployed", "start_turret_-200",
         "raised_turret_-200_hood_45", "raised_turret_+200_hood_45")] + [rl.RobotPose("h80f27", float_mm=27.0),
         rl.RobotPose("h62f27", hood=62.5, float_mm=27.0), rl.RobotPose("h45f27", hood=45.0, float_mm=27.0)]
skip = ("belt_2", "pulley_R", "pulley_J2", "top_roller", "top_roller_shaft")
for pose in poses:
    items, _ = rl.build_items(pose)
    for it in items:
        nm = it.key.split("/")[-1]
        if not it.key.startswith("shooter:") or nm not in alt: continue
        for v, w in (("16T", it.world()), ("18T", cq.Shape.cast(alt[nm].wrapped.Moved(TopLoc_Location(to_trsf(it.m)))))):
            for o in items:
                if o is it or o.key.split("/")[-1] in skip: continue
                d = BRepExtrema_DistShapeShape(w.wrapped, o.world().wrapped)
                if d.IsDone() and d.NbSolution() and d.Value() < 8.0:
                    out.setdefault(f"{nm} to {o.key.split('/')[-1]}", {}).setdefault(v, []).append(round(d.Value(), 2))
print(json.dumps({k: {v: min(x) for v, x in d.items()} for k, d in out.items()}))
'''
    r = subprocess.run([str(venv), "-c", code, str(HERE.parents[3] / "cad")], capture_output=True, text=True,
                       cwd=str(HERE.parents[3] / "cad"))
    return json.loads(r.stdout.strip().splitlines()[-1]) if r.returncode == 0 else dict(error=r.stderr[-2000:])


def main():
    a, b = option(16), option(18)
    res = dict(
        date="2026-12-12", what="S3: 16T against 18T roller pulley R, Queen Bee shooter",
        inputs=dict(r1=R1, r2=R2, gears=f"{G1}T:{G2}T", belt1="24T:24T", belt2_center_mm=C_BELT2,
                    motor=f"5203 1:1, {MOTOR_FREE_RPM:g} rpm free, {MOTOR_STALL_NM} N m stall, 16T:24T to the main",
                    drag_Nm=DRAG_NM, iw16=IW_16, feed_mps=V_FEED, cd=CD, rho=RHO,
                    slip_factor={p: round(slip(bl), 4) for p, bl in BALLS.items()},
                    note="one slip factor per piece for both pulleys (eta0 = slip x ideal exit ratio) [est]; "
                         "lift: the baseball CL(S) fit x clScale (SHOT-PHYSICS 4.4)"),
        options={"16T": a, "18T": b},
        cad_check=cad_check() if "--cad" in sys.argv else CAD_CHECK,
        decision=dict(
            choice="18T",
            reason=("Same exit-speed sensitivity (a 1% wheel error moves the 140 in landing 6.75 cm with either), but "
                    "the 18T doubles the backspin (S 0.111 against 0.053): twice the margin before squish or wear "
                    "stops the spin (7.2 against 3.6 mm of main contact radius), a spin-driven scatter 2.5 to 3 times "
                    "smaller, and about twice the turns in flight (less knuckle wobble). It costs 5.6% more wheel "
                    "speed (the 140 in shots use 72 to 74% of the solver ceiling at 12.0 V), about 0.06 s more "
                    "spin-up from rest, a 47T belt 2, an 18T pulley, and a lob lift bias about 1.7 times larger "
                    "(fitted away); "
                    "it lowers the dip, the belt tension, and the inertia slightly. Fits the CAD with no clash.")))
    (HERE / "s3_pulley.json").write_text(json.dumps(res, indent=1) + "\n", encoding="utf-8", newline="\n")
    print(json.dumps(res, indent=1))


if __name__ == "__main__":
    main()
