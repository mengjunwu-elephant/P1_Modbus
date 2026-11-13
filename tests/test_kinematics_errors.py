"""Regression tests for short kinematics error responses from the device."""

import struct
from types import SimpleNamespace

import pytest

from p1_modbus import ProtocolError, UltraArmP1Modbus
from p1_modbus.crc import append_crc
from p1_modbus.models import KinematicsInput


@pytest.fixture
def arm():
    bot = UltraArmP1Modbus("COM99", validate_limits=False)
    bot._ser = SimpleNamespace(
        is_open=True, in_waiting=0, write=lambda frame: len(frame),
        read=lambda n: b"", flush=lambda: None, close=lambda: None,
    )
    return bot


@pytest.mark.parametrize("method,address,code,reason", [
    ("coord_inverse_solution", "0033", 1, "超限"),
    ("coord_inverse_solution", "0033", 2, "耦合"),
    ("coord_inverse_solution", "0033", 3, "无解"),
    ("angle_correct_solution", "0034", 1, "超限"),
    ("angle_correct_solution", "0034", 2, "耦合"),
    ("angle_correct_solution", "0034", 3, "未知错误"),
    ("coord_inverse_solution", "0033", 255, "未知错误"),
])
def test_error_codes_raise_instead_of_becoming_angles(arm, method, address, code, reason):
    arm._rx.extend(append_crc(bytes.fromhex("2E03" + address + "02") + code.to_bytes(2, "big")))
    with pytest.raises(ProtocolError, match=f"code={code}.*{reason}"):
        getattr(arm, method)([0, 10000.0, -142, 0.0])


@pytest.mark.parametrize("method,address", [
    ("coord_inverse_solution", "0033"), ("angle_correct_solution", "0034"),
])
def test_normal_response_is_exactly_four_scaled_values(arm, method, address):
    payload = struct.pack(">hhhh", -350, 3339, 15670, -16716)
    arm._rx.extend(append_crc(bytes.fromhex("2E03" + address + "08") + payload))
    assert getattr(arm, method)([0, 20, 110, 0]) == [-3.5, 33.39, 156.7, -167.16]


@pytest.mark.parametrize("method", ["coord_inverse_solution", "angle_correct_solution"])
@pytest.mark.parametrize("payload", [b"", bytes(8)])
def test_ff_register_is_always_an_error(arm, method, payload):
    arm._rx.extend(append_crc(bytes.fromhex("2E0300FF") + bytes([len(payload)]) + payload))
    with pytest.raises(ProtocolError, match="0x00FF"):
        getattr(arm, method)([0, 20, 110, 0])


@pytest.mark.parametrize("method,address", [
    ("coord_inverse_solution", "0033"), ("angle_correct_solution", "0034"),
])
@pytest.mark.parametrize("length", [0, 1, 4, 6, 10])
def test_malformed_payload_length_never_returns_partial_result(arm, method, address, length):
    arm._rx.extend(append_crc(bytes.fromhex("2E03" + address) + bytes([length]) + bytes(length)))
    with pytest.raises(ProtocolError, match="expected 8 data bytes"):
        getattr(arm, method)([0, 20, 110, 0])


@pytest.mark.parametrize("method", ["m46_inverse_solution", "m47_forward_solution"])
def test_low_level_methods_reject_short_result_too(arm, method):
    arm.read_p1 = lambda addr, tail: b"\x00\x01"
    with pytest.raises(ProtocolError, match="code=1"):
        getattr(arm, method)(KinematicsInput((0, 20, 110, 0)))


def test_default_limits_reject_screenshot_input_before_sending():
    bot = UltraArmP1Modbus("COM99")
    bot.request = lambda *args, **kwargs: pytest.fail("invalid input reached serial")
    with pytest.raises(ValueError, match="轴2"):
        bot.coord_inverse_solution([0, 10000.0, -142, 0.0])
