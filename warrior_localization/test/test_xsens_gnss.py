"""Unit tests for the Xsens PVT -> simulator-contract conversion."""

import pytest

from warrior_localization.xsens_gnss import (
    fix_status, has_fix, position, STATUS_FIX, STATUS_GBAS_FIX, STATUS_NO_FIX, velocity_enu,
)


def test_no_fix_indoors():
    # Observed on the robot indoors: fix_type 0, flags 0, 0 satellites.
    assert not has_fix(0, 0x00)
    assert fix_status(0, 0x00) == STATUS_NO_FIX


def test_fix_type_without_fix_ok_flag_is_rejected():
    assert not has_fix(3, 0x00)


def test_3d_fix_and_rtk():
    assert fix_status(3, 0x01) == STATUS_FIX
    assert fix_status(3, 0x01 | 0x80) == STATUS_GBAS_FIX  # carrier phase fixed
    assert fix_status(3, 0x01 | 0x40) == STATUS_GBAS_FIX  # carrier phase float


def test_position_units_and_covariance():
    lat, lon, alt, cov = position(423_516_000, -830_710_000, 180_500, 20, 50)
    assert lat == pytest.approx(42.3516)
    assert lon == pytest.approx(-83.071)
    assert alt == pytest.approx(180.5)
    assert cov[0] == pytest.approx(0.02 ** 2)
    assert cov[4] == pytest.approx(0.02 ** 2)
    assert cov[8] == pytest.approx(0.05 ** 2)


def test_velocity_ned_to_enu():
    # 1 m/s north, 2 m/s east, 0.5 m/s down -> ENU (2, 1, -0.5).
    linear, cov = velocity_enu(1000, 2000, 500, 100)
    assert linear == pytest.approx((2.0, 1.0, -0.5))
    assert [cov[i * 7] for i in range(3)] == pytest.approx([0.01] * 3)
    assert all(cov[i * 7] >= 1e6 for i in range(3, 6))
    assert sum(abs(v) for i, v in enumerate(cov) if i % 7) == 0.0
