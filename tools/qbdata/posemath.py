"""Pose math for the Queen Bee config (CONFIG-GEN.md 4). Pure Python, standard library only.

A small copy of the CAD's own pose functions (cad/assemblies/shooter_parts.py turret_matrix, hood_matrix,
float_matrix, carrier_matrix), so extract and the tests run without CadQuery or numpy. Inputs and outputs are in the
CAD's units (mm, deg) unless a name says otherwise. The `--cad` cross-check (C8a) compares these with the CAD's
functions at stage ends.

Frames (CONFIG-GEN.md 4.2 to 4.7):
  robot R   floor, footprint center, +x forward (intake), +y left, +z up
  turret T  R turned by theta about the turret axis and raised by the lift h; p_R = (AX, h) + Rz(theta) p_T
  field F   red-audience glass corner, +x toward blue, +y away from the audience, meters; Pedro = F / 0.0254
"""

import math

# ------------------------------------------------------------------------------------------------ small vector math


def rz(theta_deg, x, y):
    t = math.radians(theta_deg)
    c, s = math.cos(t), math.sin(t)
    return c * x - s * y, s * x + c * y


def rot_y_about(cx, cz, deg, x, z):
    """Rotate the x-z point (x, z) about (cx, cz) by deg about +y (the CAD's R('y', deg) convention:
    x' = cos x + sin z, z' = -sin x + cos z)."""
    t = math.radians(deg)
    c, s = math.cos(t), math.sin(t)
    dx, dz = x - cx, z - cz
    return cx + c * dx + s * dz, cz - s * dx + c * dz


def wrap_deg(a):
    """Wrap to (-180, 180]."""
    a = math.fmod(a, 360.0)
    if a <= -180.0:
        a += 360.0
    elif a > 180.0:
        a -= 360.0
    return a


# ------------------------------------------------------------------------------------------------ turret frame


def turret_to_robot(p_t, theta_deg, lift_mm, axis_xy):
    """p_R = (AX_x, AX_y, h) + Rz(theta) p_T (CONFIG-GEN.md 4.3)."""
    x, y = rz(theta_deg, p_t[0], p_t[1])
    return (axis_xy[0] + x, axis_xy[1] + y, p_t[2] + lift_mm)


def cad_to_turret(p_cad, axis_xy):
    """A CAD point drawn at turret 0 and lift 0 to the turret frame: subtract the axis in x and y."""
    return (p_cad[0] - axis_xy[0], p_cad[1] - axis_xy[1], p_cad[2])


def shot_heading_robot_deg(theta_deg):
    """theta = 0 shoots -x: heading 180 + theta, wrapped."""
    return wrap_deg(180.0 + theta_deg)


def lens_axis_point(lens_t, pitch_deg, dist_mm):
    """The point dist_mm along the Limelight's optical axis, turret frame at theta 0 (it looks along -x_T, pitched
    up by pitch_deg)."""
    p = math.radians(pitch_deg)
    return (lens_t[0] - dist_mm * math.cos(p), lens_t[1], lens_t[2] + dist_mm * math.sin(p))


# ------------------------------------------------------------------------------------------------ hood and release


def hood_point(shaft_xz, phi_stow_deg, uv):
    """Hood-local (u, v) to the robot x-z plane at the stowed hood (the CAD's hood_xz)."""
    t = math.radians(phi_stow_deg)
    return (shaft_xz[0] + uv[0] * math.cos(t) - uv[1] * math.sin(t),
            shaft_xz[1] + uv[0] * math.sin(t) + uv[1] * math.cos(t))


def roller_axle(alpha_deg, float_mm, g):
    """R(alpha, f) = hood(alpha) o float(f) applied to the roller axle at rest (x-z plane, robot frame at turret 0).
    g: dict with shaft, rollerRest, hoodJ (hood-local), phiStow, floatDegAtMax, floatMax, stopHigh."""
    j = hood_point(g["shaft"], g["phiStow"], g["hoodJ"])
    x, z = g["rollerRest"]
    x, z = rot_y_about(j[0], j[1], g["floatDegAtMax"] * float_mm / g["floatMax"], x, z)
    x, z = rot_y_about(g["shaft"][0], g["shaft"][1], -(g["stopHigh"] - alpha_deg), x, z)
    return x, z


def release(alpha_deg, float_mm, g):
    """The release model of CONFIG-GEN.md 4.4 [est]. Returns dict: center_xz (robot frame at turret 0, lift 0),
    gap, elev_deg (alpha_geom), u."""
    sx, sz = g["shaft"]
    rx, rz_ = roller_axle(alpha_deg, float_mm, g)
    dx, dz = rx - sx, rz_ - sz
    d = math.hypot(dx, dz)
    ux, uz = dx / d, dz / d
    gap = d - g["rMain"] - g["rRoller"]
    k = g["rMain"] + gap / 2.0
    cx, cz = sx + k * ux, sz + k * uz
    nx, nz = -uz, ux
    elev = math.degrees(math.atan2(nz, -nx))
    return {"center_xz": (cx, cz), "gap": gap, "elev_deg": elev, "u": (ux, uz)}


def release_table(float_mm, g, lo=45, hi=80):
    """Rows for hood lo..hi deg in 1 deg steps: (hood_deg, elev_deg, rel_x_turret_mm, rel_z_mm, gap_mm)."""
    rows = []
    for a in range(lo, hi + 1):
        r = release(float(a), float_mm, g)
        rows.append((float(a), r["elev_deg"], r["center_xz"][0] - g["axis"][0], r["center_xz"][1], r["gap"]))
    return rows


# ------------------------------------------------------------------------------------------------ field frames

MM_PER_IN = 25.4


def center_mm_to_f_mm(x_center_mm, half_size_mm):
    """Field-center frame (center origin) to F (wall inside-face corner): + half of field.size."""
    return x_center_mm + half_size_mm


def alliance_flip(x, y, psi_deg, size):
    """Point reflection through the field center: (L - x, L - y, psi + 180), any length unit."""
    return size - x, size - y, wrap_deg(psi_deg + 180.0)


def robot_point_to_field(pose_xy, psi_deg, p_r_xy):
    """p_F = (x_r, y_r) + Rz(psi) p_R."""
    x, y = rz(psi_deg, p_r_xy[0], p_r_xy[1])
    return pose_xy[0] + x, pose_xy[1] + y


def ray_range(lens, direction, n_wall, c_wall, cos_limit=math.cos(math.radians(15.0))):
    """Predicted range along a ray to the plane n_w . p = c (n_w inward). None when not near square
    (n_w . d > -cos 15 deg) or the wall is behind."""
    nd = sum(a * b for a, b in zip(n_wall, direction))
    if nd > -cos_limit:
        return None
    r = (c_wall - sum(a * b for a, b in zip(n_wall, lens))) / nd
    return r if r >= 0 else None


# ------------------------------------------------------------------------------------------------ drive and counts


def wheel_free_speed_mps(rpm, wheel_d_mm, motor_turns_per_wheel_turn=1.0):
    return rpm / 60.0 * math.pi * wheel_d_mm / 1000.0 / motor_turns_per_wheel_turn


def counts_per_deg(counts_per_rev, ratio):
    return counts_per_rev * ratio / 360.0


def g_to_mps2(g):
    return g * 9.80665
