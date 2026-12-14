"""Derived config values (CONFIG-GEN.md 5.3 kind `derived`). Pure functions, standard library only.

Each function takes the input VALUES in the order the manifest lists them (CAD units: mm, deg, g) and returns the
derived value. The manifest names the inputs, so the config report shows why a derived value changed.
"""

import math

import posemath


def half_x(box):
    return box[0] / 2.0


def span(lo, hi):
    return [round(h - l, 6) for l, h in zip(lo, hi)]


def extent_front(lo, hi):
    return hi[0]


def extent_rear(lo, hi):
    return -lo[0]


def extent_left(lo, hi):
    return hi[1]


def extent_right(lo, hi):
    return -lo[1]


def wheel(axle_front, rear_xz, which):
    """Wheel contact x, y for FL, BL, FR, BR: front x from the front axle, rear x from the rear axle, y mirrored."""
    x = axle_front[0] if which[0] == "F" else rear_xz[0]
    y = axle_front[1] if which[1] == "L" else -axle_front[1]
    return [x, y]


def wheel_fl(a, r):
    return wheel(a, r, "FL")


def wheel_bl(a, r):
    return wheel(a, r, "BL")


def wheel_fr(a, r):
    return wheel(a, r, "FR")


def wheel_br(a, r):
    return wheel(a, r, "BR")


def track_width(axle_front):
    return 2.0 * axle_front[1]


def wheelbase(axle_front, rear_xz):
    return axle_front[0] - rear_xz[0]


def pattern_center(axle_front, rear_xz):
    return [(axle_front[0] + rear_xz[0]) / 2.0, 0.0]


def free_speed(rpm, wheel_d, motor_to_wheel):
    return posemath.wheel_free_speed_mps(rpm, wheel_d, motor_to_wheel)


def first(v):
    return v[0]


def second(v):
    return v[1]


def teeth_from_pitch_radius(r, module):
    return int(round(2.0 * r / module))


def ratio(driven, driver):
    return driven / driver


def counts_per_deg(counts_per_rev, gear_ratio):
    return posemath.counts_per_deg(counts_per_rev, gear_ratio)


def counts_per_mm(counts_per_rev, mm_per_turn):
    return counts_per_rev / mm_per_turn


def counts_through(counts_per_rev, driven_teeth, driver_teeth):
    """Counts per turn of the driven shaft: motor counts x driven / driver."""
    return int(round(counts_per_rev * driven_teeth / driver_teeth))


def add(a, b):
    return a + b


def twice(a):
    return 2.0 * a


def rest_gap(shaft, roller, main_d, roller_d):
    return math.hypot(roller[0] - shaft[0], roller[1] - shaft[1]) - main_d / 2.0 - roller_d / 2.0


def hood_j_stow(shaft, phi_stow, hood_j):
    x, z = posemath.hood_point(shaft, phi_stow, hood_j)
    return [round(x, 9), round(z, 9)]


def hood_ratio(sector_pitch_r, pinion_pd):
    return sector_pitch_r / (pinion_pd / 2.0)


def roller_rpm(motor_rpm, driven, driver):
    return motor_rpm * driver / driven


def surface_speed(rpm, diameter_mm):
    return rpm / 60.0 * math.pi * diameter_mm / 1000.0


def lens_x(lens):
    return lens[0]


def lens_z(lens):
    return lens[2]


def wall_direction(lens):
    """Unit vector along the lens's one non-zero horizontal axis (front +x, left +y, right -y, rear -x)."""
    x, y = lens[0], lens[1]
    if abs(x) >= abs(y):
        return [1.0 if x > 0 else -1.0, 0.0, 0.0]
    return [0.0, 1.0 if y > 0 else -1.0, 0.0]


def wall_inset(shield_face, lens):
    d = wall_direction(lens)
    along = lens[0] * d[0] + lens[1] * d[1]
    return round(shield_face - along, 6)


def imu_logo_facing(ch, hub_flip):
    """REV hub orientation from the Control Hub's mount (electronics.py CH, HUB_FLIP) [VERIFY on the hub]: the hub
    stands on its side with its outboard face at y_out; flipped 180 deg its logo faces the other side."""
    side_left = ch["y_out"] > 0
    if side_left:
        return "RIGHT" if hub_flip else "LEFT"
    return "LEFT" if hub_flip else "RIGHT"


def imu_usb_facing(ch, hub_flip):
    return "UP"


def gate_stroke(r):
    return 2.0 * r


def lens_with_lateral(lens, lateral):
    """The lens point with its lateral (y) offset replaced by a decided magnitude, keeping the side (decision 8b: the
    code constant is the user's fixed 100 mm; the CAD lens is at 95.0 mm)."""
    side = 1.0 if lens[1] >= 0 else -1.0
    return [lens[0], side * float(lateral), lens[2]]


FUNCS = {name: fn for name, fn in globals().items() if callable(fn) and not name.startswith("_")
         and fn.__module__ == __name__}
