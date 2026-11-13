"""Protocol sheet regression checks; serial access is always mocked."""

from types import SimpleNamespace

import pytest

from p1_modbus import UltraArmP1Modbus
from p1_modbus.command_address import CommandAddress as A
from p1_modbus.crc import append_crc, verify_crc
from p1_modbus.errors import ProtocolError
from p1_modbus.modbus_rtu import build_write_pdu


@pytest.mark.parametrize("method,request_hex", [
    ("move_pause", "2E10003900"),
    ("move_resume", "2E10003A00"),
    ("set_conveyor_stop", "2E10003500"),
])
def test_control_registers(method, request_hex):
    bot = UltraArmP1Modbus("COM99")
    sent = []
    bot.request = lambda frame, expect_fc=None: sent.append((frame, expect_fc)) or b""
    assert getattr(bot, method)() == 0
    assert sent == [(bytes.fromhex(request_hex), 0x10)]


@pytest.mark.parametrize("method,request_hex,data,expected", [
    ("get_end_button_state", "2E03010C00", b"\x01", 1),
    ("get_end_button_state", "2E03010C00", b"\x00", 0),
    ("get_gripper_run_status", "2E03002400", b"\x00\x01", 1),
    ("get_gripper_run_status", "2E03002400", b"\x00\x00", 0),
    ("get_gripper_angle", "2E03002000", b"\x13\xBA", 50.5),
    ("get_gripper_angle", "2E03002000", b"\x27\x10", 100.0),
])
def test_reads_decode_protocol_units(method, request_hex, data, expected):
    bot = UltraArmP1Modbus("COM99")
    sent = []
    response = append_crc(bytes.fromhex(request_hex)[:4] + bytes([len(data)]) + data)
    bot.request = lambda frame, expect_fc=None: sent.append((frame, expect_fc)) or response
    assert getattr(bot, method)() == expected
    assert sent == [(bytes.fromhex(request_hex), 3)]


@pytest.mark.parametrize("angle,wire", [(1, "0064"), (50.5, "13BA"), (100, "2710")])
def test_gripper_angle_scaled_but_speed_unscaled(angle, wire):
    bot = UltraArmP1Modbus("COM99")
    sent = []
    bot.request = lambda frame, expect_fc=None: sent.append(frame) or b""
    assert bot.set_gripper_angle(angle, 50) == 0
    assert sent == [bytes.fromhex("2E10002104" + wire + "0032")]


@pytest.mark.parametrize("data", [b"\x00", bytes(range(250)), bytes(range(255))])
def test_i2c_pymycobot_write_and_crc(data):
    bot = UltraArmP1Modbus("COM99")
    sent = []
    bot._ser = SimpleNamespace(
        is_open=True, in_waiting=0, write=lambda frame: sent.append(frame),
        flush=lambda: None, read=lambda n: b"", close=lambda: None,
    )
    bot._rx.extend(append_crc(bytes.fromhex("2E100036020100")))
    assert bot.set_i2c_data(1, 2, 1, 0x12, 0xFFFF, len(data), data) == 0
    payload = b"\x01\x02\x12\xff\xff" + bytes([len(data)]) + data
    assert sent[0][:-2] == b"\x2e\x10\x00\x36" + len(payload).to_bytes(2, "big") + payload
    assert verify_crc(sent[0])


@pytest.mark.parametrize("data", [b"\x00", b"\x0f\x24", bytes(range(255))])
def test_i2c_read_returns_byte_list(data):
    bot = UltraArmP1Modbus("COM99")
    sent = []
    response = append_crc(bytes.fromhex("2E030037") + bytes([len(data)]) + data)
    bot.request = lambda frame, expect_fc=None: sent.append((frame, expect_fc)) or response
    assert bot.set_i2c_data(1, 2, 0, 0x12, 0xFFFF, len(data), None) == list(data)
    assert sent == [(bytes.fromhex("2E03003706010212FFFF") + bytes([len(data)]), 3)]


@pytest.mark.parametrize("response", ["2E030036020001", "2E030037010F", "2E030037030F2400"])
def test_i2c_read_rejects_error_register_and_wrong_length(response):
    bot = UltraArmP1Modbus("COM99")
    bot.request = lambda frame, expect_fc=None: append_crc(bytes.fromhex(response))
    with pytest.raises(ProtocolError):
        bot.set_i2c_data(1, 1, 0, 0x12, 0xFFFF, 2, None)


def test_i2c_old_keyword_write_and_hex_tokens():
    bot = UltraArmP1Modbus("COM99")
    sent = []
    bot.request = lambda frame, expect_fc=None: sent.append(frame) or b""
    assert bot.set_i2c_data(session_id=1, packet_id=2, slave_address=0x12,
                            register_address=0xFFFF, data=b"\x0f\x24") == 0
    assert bot.set_i2c_data(1, 2, 1, 0x12, "FFFF", "02", "0F24") == 0
    assert bot.set_i2c_data(1, 2, 0x12, 0xFFFF, data=b"\x0f\x24") == 0
    assert sent[0] == sent[1] == bytes.fromhex("2E1000360008010212FFFF020F24")
    assert sent[2] == sent[0]


def test_i2c_max_read_through_serial_framing():
    bot = UltraArmP1Modbus("COM99")
    sent = []
    data = bytes(range(255))
    bot._ser = SimpleNamespace(
        is_open=True, in_waiting=0, write=lambda frame: sent.append(frame),
        flush=lambda: None, read=lambda n: b"", close=lambda: None,
    )
    bot._rx.extend(append_crc(bytes.fromhex("2E030037FF") + data))
    assert bot.set_i2c_data(1, 2, 0, 0x12, 0xFFFF, 255, None) == list(data)
    assert sent == [append_crc(bytes.fromhex("2E03003706010212FFFFFF"))]


@pytest.mark.parametrize("args", [
    (1, 1, 1, 0x12, 0xFFFF, 0, b""),
    (1, 1, 1, 0x12, 0xFFFF, 256, bytes(256)),
    (1, 1, 1, 0x12, 0xFFFF, 2, b"\x01"),
    (1, 1, 0, 0x12, 0xFFFF, 2, b"\x01\x02"),
    (1, 1, 2, 0x12, 0xFFFF, 2, None),
    (1, 1, 0, 126, 0xFFFF, 2, None),
    (256, 1, 0, 0x12, 0xFFFF, 2, None),
    (1, -1, 0, 0x12, 0xFFFF, 2, None),
    (1, 1, 0, 0x12, 65536, 2, None),
])
def test_i2c_invalid_arguments_never_send(args):
    bot = UltraArmP1Modbus("COM99")
    def unexpected_request(*args, **kwargs):
        pytest.fail("invalid parameters reached serial transport")
    bot.request = unexpected_request
    with pytest.raises(ValueError):
        bot.set_i2c_data(*args)


def test_generic_write_rejects_length_wrap():
    with pytest.raises(ValueError):
        build_write_pdu(A.M25, bytes(256))
