from mycobotpro450_modbus.modbus import ModbusRTU


def test_crc_ok_distinguishes_8_and_10_byte_write_ack():
    client = ModbusRTU.__new__(ModbusRTU)

    # 用户实机日志：8 字节截断帧 CRC 不通
    truncated = bytes.fromhex("2d10001000000001")
    assert len(truncated) == 8
    assert client._crc_ok(truncated) is False

    # 实机完整 10 字节写应答
    full = bytes.fromhex("2d100010000000019248")
    assert len(full) == 10
    assert client._crc_ok(full) is True
    assert client._parse_write_response(full) == 1

    # 标准 8 字节写应答仍可用，解析为 1（写成功）
    std_payload = bytes.fromhex("2d1000100001")
    std = std_payload + client.crc16(std_payload)
    assert len(std) == 8
    assert client._crc_ok(std) is True
    assert client._parse_write_response(std) == 1


def test_arrival_feedback_still_10_bytes():
    client = ModbusRTU.__new__(ModbusRTU)
    payload = bytes.fromhex("2d10005b00070000")
    frame = payload + client.crc16(payload)
    assert len(frame) == 10
    assert client._crc_ok(frame) is True
    assert client._parse_write_response(frame) == 0
