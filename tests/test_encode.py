import pytest

from mycobotpro450_modbus.pro450 import _encode_angle, _encode_coord_value


def test_encode_angle_negative_within_range():
    assert _encode_angle(-1) == 0xFF9C
    assert _encode_angle(-180) == 0xB9B0


def test_encode_angle_rejects_overflow():
    with pytest.raises(ValueError):
        _encode_angle(-1000)
    with pytest.raises(ValueError):
        _encode_angle(-328)


def test_encode_coord_xyz_and_rpy():
    assert _encode_coord_value(1, -12.3) == (-123) & 0xFFFF
    assert _encode_coord_value(4, -12.3) == (-1230) & 0xFFFF
