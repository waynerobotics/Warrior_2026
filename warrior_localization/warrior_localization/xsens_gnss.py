"""
Convert Xsens MTi GNSS PVT (u-blox NAV-PVT fields) into the simulator contract.

The MTi-680G simulator publishes antenna-point NavSatFix on ``/gnss`` and
antenna-point ENU velocity on ``/gnss/velocity``. The real receiver's raw PVT
carries the same quantities with u-blox units and NED velocity.
"""

FIX_TYPE_2D = 2
FIX_TYPE_3D = 3
FIX_TYPE_GNSS_DEAD_RECKONING = 4
FLAGS_GNSS_FIX_OK = 0x01
FLAGS_CARRIER_PHASE_MASK = 0xC0

# sensor_msgs/NavSatStatus values (kept here so this module needs no ROS import).
STATUS_NO_FIX = -1
STATUS_FIX = 0
STATUS_GBAS_FIX = 2  # carrier-phase (RTK float/fixed) solution


def has_fix(fix_type, flags):
    """Return True when the receiver reports a usable position/velocity solution."""
    return (fix_type in (FIX_TYPE_2D, FIX_TYPE_3D, FIX_TYPE_GNSS_DEAD_RECKONING)
            and bool(flags & FLAGS_GNSS_FIX_OK))


def fix_status(fix_type, flags):
    """Map u-blox fix type and flags to a NavSatStatus status value."""
    if not has_fix(fix_type, flags):
        return STATUS_NO_FIX
    if flags & FLAGS_CARRIER_PHASE_MASK:
        return STATUS_GBAS_FIX
    return STATUS_FIX


def position(lat_e7, lon_e7, height_mm, h_acc_mm, v_acc_mm):
    """Return (latitude, longitude, altitude, diagonal ENU covariance 3x3 row-major)."""
    horizontal = h_acc_mm * 1e-3
    vertical = v_acc_mm * 1e-3
    covariance = [horizontal ** 2, 0.0, 0.0,
                  0.0, horizontal ** 2, 0.0,
                  0.0, 0.0, vertical ** 2]
    return lat_e7 * 1e-7, lon_e7 * 1e-7, height_mm * 1e-3, covariance


def velocity_enu(vel_n_mm_s, vel_e_mm_s, vel_d_mm_s, s_acc_mm_s):
    """
    Return ((east, north, up) m/s, 6x6 twist covariance row-major).

    Angular terms are unknown to the receiver; they get a large variance so a
    consumer reading the full matrix never treats them as measured.
    """
    linear = (vel_e_mm_s * 1e-3, vel_n_mm_s * 1e-3, -vel_d_mm_s * 1e-3)
    variance = (s_acc_mm_s * 1e-3) ** 2
    covariance = [0.0] * 36
    for axis in range(3):
        covariance[axis * 7] = variance
    for axis in range(3, 6):
        covariance[axis * 7] = 1e6
    return linear, covariance
