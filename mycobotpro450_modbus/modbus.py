import logging
import serial
import threading
import time

logger = logging.getLogger(__name__)

# Modbus 到位反馈寄存器地址（对应 pymycobot 协议 0x5B）
ARRIVAL_FEEDBACK_ADDR = 0x005B
# 运动到位默认超时（秒），对齐 pymycobot 运动等待量级
DEFAULT_MOTION_TIMEOUT = 300


class ModbusRTU:
    def __init__(
        self,
        port,
        baudrate=115200,
        slave=0x2D,
        timeout=5,
        debug=False,
        motion_timeout=DEFAULT_MOTION_TIMEOUT,
    ):
        self.port = port
        self.baud = baudrate
        self.slave = slave
        self.timeout = timeout
        self.debug = debug
        self.motion_timeout = motion_timeout
        self._lock = threading.RLock()

        if self.debug:
            self._setup_debug_logging()

        with self._lock:
            self.ser = serial.Serial(
                port=self.port,
                baudrate=self.baud,
                timeout=self.timeout,
            )

    def _setup_debug_logging(self):
        """为模块 logger 挂载 StreamHandler（本地时间），避免重复添加。"""
        logger.setLevel(logging.DEBUG)
        marker = "_mycobotpro450_modbus_debug"
        if any(getattr(h, marker, False) for h in logger.handlers):
            return
        handler = logging.StreamHandler()
        setattr(handler, marker, True)
        handler.setLevel(logging.DEBUG)
        handler.setFormatter(logging.Formatter(
            fmt="%(asctime)s.%(msecs)03d [%(levelname)s] %(message)s",
            datefmt="%Y-%m-%d %H:%M:%S",
        ))
        logger.addHandler(handler)
        logger.propagate = False

    def crc16(self, data: bytes):
        crc = 0xFFFF
        for pos in data:
            crc ^= pos
            for _ in range(8):
                if crc & 0x01:
                    crc >>= 1
                    crc ^= 0xA001
                else:
                    crc >>= 1
        return crc.to_bytes(2, byteorder="little")

    def _crc_ok(self, frame: bytes) -> bool:
        if len(frame) < 4:
            return False
        return frame[-2:] == self.crc16(frame[:-2])

    def _raise_if_exception(self, frame: bytes):
        if len(frame) >= 3 and (frame[1] & 0x80):
            code = frame[2]
            if self.debug:
                logger.error(
                    "Modbus exception func=0x%02x code=%d frame=%s",
                    frame[1], code, frame.hex(),
                )
            raise ValueError(f"Modbus exception: func=0x{frame[1]:02x} code={code}")

    def _validate_crc(self, frame: bytes):
        if len(frame) < 4:
            if self.debug:
                logger.error(
                    "Response too short: %d bytes, data=%s",
                    len(frame), frame.hex(),
                )
            raise ValueError(f"Response too short: {len(frame)} bytes")
        data = frame[:-2]
        crc_recv = frame[-2:]
        crc_calc = self.crc16(data)
        if crc_recv != crc_calc:
            if self.debug:
                logger.error(
                    "CRC ERROR recv=%s calc=%s frame=%s",
                    crc_recv.hex(), crc_calc.hex(), frame.hex(),
                )
            raise ValueError(
                f"CRC ERROR recv={crc_recv.hex()} calc={crc_calc.hex()}"
            )
        return frame

    def _recv_frame(self, timeout=None):
        """
        按功能码拼出一整帧，做 CRC 校验，并拒绝异常帧。

        对 0x10 写应答：
        - 0x005B 到位反馈固定 10 字节
        - 其它地址先按标准 8 字节校验；CRC 失败则再读成 10 字节
          （设备可能回：地址+数量+状态字+CRC）
        """
        if timeout is None:
            timeout = self.timeout
        start_time = time.time()
        resp = b""
        # 非 0x5B 的 0x10：8 字节 CRC 失败后改为等待 10 字节
        write_resp_need_10 = False

        while time.time() - start_time < timeout:
            chunk = self.ser.read(1)
            if not chunk:
                time.sleep(0.01)
                continue

            resp += chunk
            if len(resp) < 2:
                continue

            func = resp[1]
            if func & 0x80:
                if len(resp) >= 5:
                    resp = resp[:5]
                    break
                continue

            if func == 0x03:
                if len(resp) < 3:
                    continue
                expected = 3 + resp[2] + 2
                if len(resp) >= expected:
                    resp = resp[:expected]
                    break
                continue

            if func == 0x10:
                if len(resp) < 4:
                    continue
                reg = (resp[2] << 8) | resp[3]
                if reg == ARRIVAL_FEEDBACK_ADDR or write_resp_need_10:
                    if len(resp) >= 10:
                        resp = resp[:10]
                        break
                    continue

                if len(resp) >= 8:
                    candidate = resp[:8]
                    if self._crc_ok(candidate):
                        resp = candidate
                        break
                    # 标准 8 字节 ACK CRC 不通，改按带状态字的 10 字节帧收
                    write_resp_need_10 = True
                    if self.debug:
                        logger.debug(
                            "0x10 8-byte CRC failed, try 10-byte status frame: %s",
                            candidate.hex(),
                        )
                    if len(resp) >= 10:
                        resp = resp[:10]
                        break
                continue

            # 未知功能码：继续攒字节直到超时
            continue

        if self.debug:
            if resp:
                logger.debug("RECV (%d bytes): %s", len(resp), resp.hex())
            else:
                logger.debug("RECV (0 bytes): <empty>")

        if not resp:
            if self.debug:
                logger.error("No response from device (timeout)")
            return None

        frame = self._validate_crc(resp)
        self._raise_if_exception(frame)
        return frame

    def _send_frame(self, payload: bytes, clear_buffer=True):
        frame = payload + self.crc16(payload)
        if self.debug:
            logger.debug("SEND (%d bytes): %s", len(frame), frame.hex())
        if clear_buffer:
            self.ser.reset_input_buffer()
        self.ser.write(frame)
        self.ser.flush()
        return frame

    def send(self, payload: bytes, resp_len=None):
        with self._lock:
            self._send_frame(payload)
            resp = self._recv_frame(timeout=self.timeout)
            if resp is None:
                return -1
            return resp

    def _parse_write_response(self, resp: bytes) -> int:
        """
        解析 0x10 写应答为状态码整数。

        - 10 字节（地址+数量+状态+CRC）：返回状态字
        - 8 字节标准 ACK：返回 1 表示写成功
        """
        if len(resp) >= 10:
            status = (resp[6] << 8) | resp[7]
            if getattr(self, "debug", False):
                logger.debug("Write status: %s", status)
            return status
        return 1

    def write_multiple_regs(
        self,
        reg_addr,
        values=None,
        wait_arrival=False,
        _async=False,
        motion_timeout=None,
    ):
        """
        写入多个寄存器（线程安全）

        Args:
            reg_addr: 起始寄存器地址
            values: 寄存器值列表；空列表表示协议中的 0 寄存器写入
            wait_arrival: 是否等待 0x5B 到位反馈（运动指令）
            _async: True 时发送并读完写应答后返回 1，不等待到位
            motion_timeout: 到位等待超时（秒），默认 self.motion_timeout

        Returns:
            int: 普通写返回应答状态码（10 字节帧为状态字，8 字节 ACK 为 1）；
                 运动到位返回 0x5B 状态码；_async 运动指令返回 1；
                 无响应/超时返回 -1
        """
        if values is None:
            values = []

        with self._lock:
            addr_h = (reg_addr >> 8) & 0xFF
            addr_l = reg_addr & 0xFF
            reg_count = len(values)
            num_h = (reg_count >> 8) & 0xFF
            num_l = reg_count & 0xFF
            byte_count = reg_count * 2

            data_bytes = bytearray()
            for value in values:
                v = int(value) & 0xFFFF
                data_bytes.extend([(v >> 8) & 0xFF, v & 0xFF])

            payload = bytes([
                self.slave,
                0x10,
                addr_h, addr_l,
                num_h, num_l,
                byte_count,
            ]) + bytes(data_bytes)

            def _read_write_ack():
                ack = self._recv_frame(timeout=self.timeout)
                if ack is None:
                    return None
                if len(ack) < 6 or ack[1] != 0x10:
                    if self.debug:
                        logger.error("Unexpected write ACK: %s", ack.hex())
                    raise ValueError(f"Unexpected write ACK: {ack.hex()}")
                ack_addr = (ack[2] << 8) | ack[3]
                if ack_addr != reg_addr:
                    if self.debug:
                        logger.error(
                            "Write ACK addr mismatch: expect=0x%04x got=0x%04x frame=%s",
                            reg_addr, ack_addr, ack.hex(),
                        )
                    raise ValueError(
                        f"Write ACK addr mismatch: expect=0x{reg_addr:04x} "
                        f"got=0x{ack_addr:04x}"
                    )
                return ack

            # 异步：发送 + 读完写应答，不等待 0x5B
            if wait_arrival and _async:
                self._send_frame(payload)
                if _read_write_ack() is None:
                    return -1
                return 1

            if wait_arrival:
                if motion_timeout is None:
                    motion_timeout = self.motion_timeout
                self._send_frame(payload)
                if _read_write_ack() is None:
                    return -1
                arrival = self._recv_frame(timeout=motion_timeout)
                if arrival is None:
                    return -1
                if (
                    len(arrival) < 10
                    or arrival[1] != 0x10
                    or ((arrival[2] << 8) | arrival[3]) != ARRIVAL_FEEDBACK_ADDR
                ):
                    if self.debug:
                        logger.error("Unexpected arrival feedback: %s", arrival.hex())
                    raise ValueError(f"Unexpected arrival feedback: {arrival.hex()}")
                status = (arrival[6] << 8) | arrival[7]
                if self.debug:
                    logger.debug("Arrival status: %s", status)
                return status

            self._send_frame(payload)
            resp = self._recv_frame(timeout=self.timeout)
            if resp is None:
                return -1
            return self._parse_write_response(resp)

    def read_reg(self, reg_addr, reg_len=1):
        """读取寄存器数据（线程安全）。无响应时返回 -1。"""
        with self._lock:
            addr_h = (reg_addr >> 8) & 0xFF
            addr_l = reg_addr & 0xFF
            num_h = (reg_len >> 8) & 0xFF
            num_l = reg_len & 0xFF

            payload = bytes([
                self.slave,
                0x03,
                addr_h, addr_l,
                num_h, num_l,
            ])
            resp = self.send(payload)
            if resp == -1:
                return -1
            byte_count = resp[2]
            data = resp[3:3 + byte_count]
            if len(data) < byte_count:
                raise ValueError(
                    f"Incomplete register data: expect {byte_count} bytes, got {len(data)}"
                )
            if byte_count == 2:
                return (data[0] << 8) | data[1]

            values = []
            for i in range(0, byte_count, 2):
                if i + 1 >= len(data):
                    break
                values.append((data[i] << 8) | data[i + 1])
            return values

    def close(self):
        """安全关闭串口连接"""
        if hasattr(self, "ser") and self.ser.is_open:
            self.ser.close()

    def __enter__(self):
        return self

    def __exit__(self, exc_type, exc_val, exc_tb):
        self.close()
