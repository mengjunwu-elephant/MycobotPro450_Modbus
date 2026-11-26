import logging
import time

from .address import CommandAddress
from .modbus import ModbusRTU

logger = logging.getLogger(__name__)


def _to_signed16(val):
    return val - 65536 if val > 32767 else val


def _to_reg16(scaled_value, name="value"):
    """将已缩放整数限制在 int16 范围后写入 uint16 寄存器。"""
    scaled = int(round(scaled_value))
    if scaled < -32768 or scaled > 32767:
        raise ValueError(
            f"{name} out of int16 range after scaling: {scaled_value} -> {scaled}"
        )
    return scaled & 0xFFFF


def _encode_angle(angle):
    """角度×100 后按 int16 二进制补码存入 uint16。"""
    return _to_reg16(angle * 100, name=f"angle({angle})")


def _encode_coord_value(axis, value):
    """x/y/z×10，rx/ry/rz×100，按 int16 补码存入 uint16。"""
    if axis <= 3:
        return _to_reg16(value * 10, name=f"coord{axis}({value})")
    return _to_reg16(value * 100, name=f"coord{axis}({value})")


def _u16_pairs_to_i32(raw):
    """将成对的 uint16（高字在前）转为 int32 列表。无响应时透传 -1。"""
    if raw == -1:
        return -1
    if not isinstance(raw, list):
        raise ValueError(f"Expected register list, got: {raw!r}")
    if len(raw) % 2 != 0:
        raise ValueError(f"Encoder register count must be even, got {len(raw)}")
    values = []
    for i in range(0, len(raw), 2):
        val = (raw[i] << 16) | raw[i + 1]
        if val >= 0x80000000:
            val -= 0x100000000
        values.append(val)
    return values


def _as_reg_list(raw, expect_len=None):
    """将 read_reg 结果规范为列表，并可选校验长度。无响应时透传 -1。"""
    if raw == -1:
        return -1
    values = list(raw) if isinstance(raw, list) else [raw]
    if expect_len is not None and len(values) < expect_len:
        raise ValueError(
            f"Register response too short: expect>={expect_len}, got {len(values)}"
        )
    return values


class Pro450(ModbusRTU):
    # ==================== 版本 / 型号 ====================

    def get_system_modify_version(self):
        """获取主控更正版本号"""
        return self.read_reg(CommandAddress.SYSTEM_MODIFY_VERSION, 1)

    def get_system_version(self):
        """获取主控版本号"""
        value = self.read_reg(CommandAddress.SYSTEM_VERSION, 1)
        return -1 if value == -1 else value / 10

    def get_robot_type(self):
        """获取机器人型号（如 4500）"""
        return self.read_reg(CommandAddress.ROBOT_TYPE, 1)

    def get_tool_modify_version(self):
        """获取末端更正版本号"""
        return self.read_reg(CommandAddress.TOOL_MODIFY_VERSION, 1)

    def get_atom_version(self):
        """获取末端版本号"""
        value = self.read_reg(CommandAddress.ATOM_VERSION, 1)
        return -1 if value == -1 else value / 10

    # ==================== 模式 / 状态读取 ====================

    def get_fresh_mode(self):
        """获取运动模式：0-插补，1-刷新"""
        return self.read_reg(CommandAddress.FRESH_MODE, 1)

    def set_fresh_mode(self, mode):
        """
        设置运动模式

        Args:
            mode: 0-插补（队列），1-刷新（可打断）
        """
        return self.write_multiple_regs(CommandAddress.SET_FRESH_MODE, [mode])

    def get_control_mode(self):
        """获取控制模式：0-位置，1-力矩"""
        return self.read_reg(CommandAddress.CONTROL_MODE, 1)

    def set_control_mode(self, mode=0):
        """
        设置控制模式

        Args:
            mode: 0-位置模式，1-力矩模式
        """
        return self.write_multiple_regs(CommandAddress.SET_CONTROL_MODE, [mode])

    def set_free_mode(self, mode):
        """
        设置自由模式（推断自 pymycobot SET_FREE_MODE / 协议地址 0x1A）

        Args:
            mode: 0/1
        """
        return self.write_multiple_regs(CommandAddress.SET_FREE_MODE, [mode])

    def is_free_mode(self):
        """读取是否处于自由模式"""
        return self.read_reg(CommandAddress.FREE_MODE, 1)

    def get_communication_mode(self):
        """获取通信模式：0-socket，1-485"""
        return self.read_reg(CommandAddress.COMMUNICATION_MODE, 1)

    def set_communication_mode(self, protocol_mode=0):
        """
        设置通信模式

        Args:
            protocol_mode: 0-socket，1-485（与协议读说明一致）
        """
        return self.write_multiple_regs(
            CommandAddress.SET_COMMUNICATION_MODE, [protocol_mode]
        )

    def get_debug_state(self):
        """
        获取 debug 日志模式（0~7 位掩码，对齐 pymycobot）
        """
        return self.read_reg(CommandAddress.DEBUG_STATE, 1)

    def set_debug_state(self, log_state):
        """
        设置 debug 日志模式

        Args:
            log_state: 0~7 位掩码
                0 无日志；1 常规；2 运动；4 电机频率；可组合
        """
        return self.write_multiple_regs(CommandAddress.SET_DEBUG_STATE, [log_state])

    def is_power_on(self):
        """检查上电状态"""
        return self.read_reg(CommandAddress.POWER_STATUS, 1)

    def get_error_information(self):
        """获取运动报警信息"""
        return self.read_reg(CommandAddress.ERROR_INFO, 1)

    def get_robot_status(self):
        """获取机器人运动相关状态（20 个寄存器 / 40 字节，含软件报错段）"""
        return _as_reg_list(self.read_reg(CommandAddress.ROBOT_STATUS, 20), 20)

    def get_motors_run_err(self):
        """获取电机运动中报错（6 关节）"""
        return _as_reg_list(self.read_reg(CommandAddress.MOTORS_RUN_ERR, 6), 6)

    def get_comm_error_counts(self, joint_id=None):
        """
        读取通信异常次数

        Args:
            joint_id: 1~6 返回该关节 4 个计数；None 返回 6 关节共 24 个值

        Returns:
            每个关节 4 项：[关节发送异常, 关节获取异常, 末端发送异常, 末端读取异常]
        """
        raw = _as_reg_list(self.read_reg(CommandAddress.COMM_ERROR_COUNTS, 24), 24)
        if raw == -1:
            return -1
        if joint_id is None:
            return [raw[i:i + 4] for i in range(0, 24, 4)]
        start = (joint_id - 1) * 4
        return raw[start:start + 4]

    def get_angles(self):
        """获取所有关节角度（单位：度）"""
        raw = _as_reg_list(self.read_reg(CommandAddress.ANGLES, 6), 6)
        if raw == -1:
            return -1
        return [_to_signed16(d) / 100 for d in raw]

    def get_coords(self):
        """获取末端坐标系坐标（位置单位：mm，旋转单位：度）"""
        raw = _as_reg_list(self.read_reg(CommandAddress.COORDS, 6), 6)
        if raw == -1:
            return -1
        return [
            _to_signed16(raw[0]) / 10,
            _to_signed16(raw[1]) / 10,
            _to_signed16(raw[2]) / 10,
            _to_signed16(raw[3]) / 100,
            _to_signed16(raw[4]) / 100,
            _to_signed16(raw[5]) / 100,
        ]

    def is_motor_pause(self):
        """检查运动暂停状态"""
        return self.read_reg(CommandAddress.MOTOR_PAUSE, 1)

    def is_in_position(self, data, mode=0, threshold=None):
        """
        判断是否到达目标点（对齐 pymycobot：传入目标后比较）

        Args:
            data: 目标列表，角度 len=6 或坐标 len=6
            mode: 0-角度，1-坐标
            threshold: 容差；角度默认 1°，坐标默认 xyz=1mm、rpy=1°

        Returns:
            1 到位；0 未到位；-1 参数错误
        """
        try:
            if mode == 0:
                if threshold is None:
                    threshold = 1.0
                current = self.get_angles()
                if current == -1 or len(data) != 6 or len(current) != 6:
                    return -1
                for target, now in zip(data, current):
                    if abs(float(target) - float(now)) > threshold:
                        return 0
                return 1

            if mode == 1:
                if threshold is None:
                    threshold = (1.0, 1.0, 1.0, 1.0, 1.0, 1.0)
                elif not isinstance(threshold, (list, tuple)):
                    threshold = (threshold,) * 6
                current = self.get_coords()
                if current == -1 or len(data) != 6 or len(current) != 6:
                    return -1
                for target, now, thr in zip(data, current, threshold):
                    if abs(float(target) - float(now)) > float(thr):
                        return 0
                return 1

            return -1
        except Exception:
            return -1

    def is_moving(self):
        """检查机器人是否正在运动"""
        return self.read_reg(CommandAddress.IS_MOVING, 1)

    def get_encoders(self):
        """获取全关节编码器值（6 个 int32）"""
        raw = self.read_reg(CommandAddress.ENCODERS, 12)
        return _u16_pairs_to_i32(raw)

    def get_zero_pos(self):
        """获取零位编码器值（6 个 int32）"""
        raw = self.read_reg(CommandAddress.ZERO_POS, 12)
        return _u16_pairs_to_i32(raw)

    def is_init_calibration(self):
        """
        获取零位校准状态

        Returns:
            list: [全局状态, j1, j2, j3, j4, j5, j6]
        """
        return _as_reg_list(self.read_reg(CommandAddress.INIT_CALIBRATION, 7), 7)

    def get_joint_min_angles(self):
        """获取全关节最小限位（度）"""
        raw = _as_reg_list(self.read_reg(CommandAddress.JOINT_MIN_ANGLES, 6), 6)
        if raw == -1:
            return -1
        return [_to_signed16(v) / 100 for v in raw]

    def get_joint_max_angles(self):
        """获取全关节最大限位（度）"""
        raw = _as_reg_list(self.read_reg(CommandAddress.JOINT_MAX_ANGLES, 6), 6)
        if raw == -1:
            return -1
        return [_to_signed16(v) / 100 for v in raw]

    def get_joint_min_angle(self, joint_id):
        """获取指定关节最小限位（度）"""
        values = self.get_joint_min_angles()
        return -1 if values == -1 else values[joint_id - 1]

    def get_joint_max_angle(self, joint_id):
        """获取指定关节最大限位（度）"""
        values = self.get_joint_max_angles()
        return -1 if values == -1 else values[joint_id - 1]

    def get_max_speed(self, mode=None):
        """
        获取最大运行速度

        Args:
            mode: 0-角度速度，1-坐标速度；None 返回 [angle, coord]
        """
        values = _as_reg_list(self.read_reg(CommandAddress.GET_MAX_SPEED, 2), 1)
        if values == -1:
            return -1
        if mode is None:
            return values
        if mode < 0 or mode >= len(values):
            raise ValueError(f"Invalid speed mode={mode}, got {len(values)} values")
        return values[mode]

    def get_max_acc(self, mode=None):
        """
        获取最大加速度

        Args:
            mode: 0-角度加速度，1-坐标加速度；None 返回 [angle, coord]
        """
        values = _as_reg_list(self.read_reg(CommandAddress.GET_MAX_ACC, 2), 1)
        if values == -1:
            return -1
        if mode is None:
            return values
        if mode < 0 or mode >= len(values):
            raise ValueError(f"Invalid acc mode={mode}, got {len(values)} values")
        return values[mode]

    def get_digital_input(self):
        """获取末端 IO 状态（4 路：1-2 输入，3-4 按钮）"""
        return _as_reg_list(self.read_reg(CommandAddress.DIGITAL_IO_INPUT, 4), 4)

    def get_base_io_input(self, pin_no=None):
        """
        获取底座 IO 输入状态

        Args:
            pin_no: 1~12 返回单路；None 返回全部 12 路
        """
        values = _as_reg_list(self.read_reg(CommandAddress.BASE_IO_INPUT, 12), 12)
        if values == -1:
            return -1
        if pin_no is None:
            return values
        if pin_no < 1 or pin_no > len(values):
            raise ValueError(f"Invalid pin_no={pin_no}")
        return values[pin_no - 1]

    def get_servos_speed(self):
        """获取各关节伺服速度"""
        raw = _as_reg_list(self.read_reg(CommandAddress.SERVOS_SPEED, 6), 6)
        if raw == -1:
            return -1
        return [_to_signed16(i) for i in raw]

    def get_servos_current(self):
        """获取各关节伺服电流"""
        raw = _as_reg_list(self.read_reg(CommandAddress.SERVOS_CURRENT, 6), 6)
        if raw == -1:
            return -1
        return [_to_signed16(i) for i in raw]

    def get_servos_status(self):
        """获取各关节伺服状态"""
        raw = _as_reg_list(self.read_reg(CommandAddress.SERVOS_STATUS, 6), 6)
        if raw == -1:
            return -1
        return [_to_signed16(i) for i in raw]

    def get_motor_temps(self):
        """获取各关节驱动板温度（无符号原值，6 个整数）"""
        return _as_reg_list(self.read_reg(CommandAddress.MOTOR_TEMPS, 6), 6)

    # ==================== 系统与安全设置 ====================

    def power_on(self):
        """机器人上电"""
        return self.write_multiple_regs(CommandAddress.POWER_ON, [])

    def power_off(self):
        """机器人掉电"""
        return self.write_multiple_regs(CommandAddress.POWER_OFF, [])

    def clear_error_information(self):
        """清除运动报错"""
        return self.write_multiple_regs(CommandAddress.CLEAR_MOTION_ERROR, [])

    def over_limit_return_zero(self):
        """超限回零（仅插补模式可使用），等待到位反馈"""
        return self.write_multiple_regs(
            CommandAddress.RETURN_TO_ZERO, [], wait_arrival=True
        )

    def servo_restore(self, joint=254):
        """
        清除电机报错

        Args:
            joint: 关节号 1-6（具体关节），254（所有关节）
        """
        return self.write_multiple_regs(CommandAddress.CLEAR_MOTOR_ERROR, [joint])

    def set_servo_calibration(self, joint_id):
        """
        单关节零位校准

        Args:
            joint_id: 关节号 1-6
        """
        return self.write_multiple_regs(
            CommandAddress.SET_SERVO_CALIBRATION, [joint_id]
        )

    def set_servos_calibration(self):
        """依次校准全部关节零位"""
        results = []
        for joint_id in range(1, 7):
            results.append(self.set_servo_calibration(joint_id))
        return results

    def set_joint_max_angle(self, joint_id, degree):
        """
        设置单关节最大限位

        Args:
            joint_id: 1-6
            degree: 角度（度）
        """
        return self.write_multiple_regs(
            CommandAddress.SET_JOINT_MAX_ANGLE,
            [joint_id, _encode_angle(degree)],
        )

    def set_joint_min_angle(self, joint_id, degree):
        """
        设置单关节最小限位

        Args:
            joint_id: 1-6
            degree: 角度（度）
        """
        return self.write_multiple_regs(
            CommandAddress.SET_JOINT_MIN_ANGLE,
            [joint_id, _encode_angle(degree)],
        )

    def set_max_speed(self, mode, max_speed):
        """
        设置最大运行速度

        Args:
            mode: 0-角度速度，1-坐标速度
            max_speed: 速度值
        """
        return self.write_multiple_regs(
            CommandAddress.SET_MAX_SPEED, [mode, max_speed]
        )

    def set_max_acc(self, mode, max_acc):
        """
        设置最大加速度

        Args:
            mode: 0-角度加速度，1-坐标加速度
            max_acc: 加速度值
        """
        return self.write_multiple_regs(
            CommandAddress.SET_MAX_ACC, [mode, max_acc]
        )

    # ==================== 运动控制 ====================

    def send_angle(self, joint, angle, speed, _async=False):
        """
        单关节控制

        Args:
            joint: 关节号 1-6
            angle: 目标角度（度）
            speed: 运动速度 1-100
            _async: True 只发送不等待到位，返回 1；False 等待 0x5B 并返回状态码
        """
        values = [joint, _encode_angle(angle), speed]
        return self.write_multiple_regs(
            CommandAddress.SINGLE_ANGLE, values, wait_arrival=True, _async=_async
        )

    def send_angles(self, angles, speed, _async=False):
        """
        多关节控制（到位后有第二层 0x5B 反馈）

        Args:
            angles: 6个关节角度列表 [j1, j2, j3, j4, j5, j6]（度）
            speed: 运动速度 1-100
            _async: True 只发送不等待到位，返回 1；False 等待 0x5B 并返回状态码
        """
        values = [_encode_angle(a) for a in angles] + [speed]
        return self.write_multiple_regs(
            CommandAddress.MULTIPLE_ANGLES, values, wait_arrival=True, _async=_async
        )

    def send_coord(self, joint, coord_value, speed, _async=False):
        """
        单坐标控制

        Args:
            joint: 坐标轴 1-6 (1:x, 2:y, 3:z, 4:rx, 5:ry, 6:rz)
            coord_value: 坐标值 (x,y,z单位mm; rx,ry,rz单位度)
            speed: 运动速度 1-100
            _async: True 只发送不等待到位，返回 1；False 等待 0x5B 并返回状态码
        """
        values = [joint, _encode_coord_value(joint, coord_value), speed]
        return self.write_multiple_regs(
            CommandAddress.SINGLE_COORD, values, wait_arrival=True, _async=_async
        )

    def send_coords(self, coords, speed, _async=False):
        """
        多坐标控制

        Args:
            coords: 坐标列表 [x, y, z, rx, ry, rz] (x,y,z单位mm; rx,ry,rz单位度)
            speed: 运动速度 1-100
            _async: True 只发送不等待到位，返回 1；False 等待 0x5B 并返回状态码
        """
        values = [_encode_coord_value(i + 1, c) for i, c in enumerate(coords)] + [speed]
        return self.write_multiple_regs(
            CommandAddress.MULTIPLE_COORDS, values, wait_arrival=True, _async=_async
        )

    def pause(self, gentle_stop=True):
        """
        运动暂停

        Args:
            gentle_stop: True-缓停, False-急停
        """
        stop_type = 1 if gentle_stop else 0
        return self.write_multiple_regs(CommandAddress.PAUSE_MOTION, [stop_type])

    def resume(self):
        """运动继续"""
        return self.write_multiple_regs(CommandAddress.RESUME_MOTION, [])

    def stop(self, mode=True):
        """
        运动停止

        Args:
            mode: True-缓停, False-急停
        """
        stop_type = 1 if mode else 0
        return self.write_multiple_regs(CommandAddress.STOP_MOTION, [stop_type])

    def jog_angle(self, joint, direction, speed, _async=True):
        """
        关节持续运动

        Args:
            joint: 关节号 1-6
            direction: 运动方向 0/1
            speed: 运动速度 1-100
            _async: 默认 True（对齐 pymycobot）；False 时等待到位反馈
        """
        values = [joint, direction, speed]
        return self.write_multiple_regs(
            CommandAddress.CONTINUOUS_JOINT, values, wait_arrival=True, _async=_async
        )

    def jog_coord(self, axis, direction, speed, _async=True):
        """
        坐标持续运动

        Args:
            axis: 坐标轴 1-6 (1:x, 2:y, 3:z, 4:rx, 5:ry, 6:rz)
            direction: 运动方向 0/1
            speed: 运动速度 1-100
            _async: 默认 True（对齐 pymycobot）；False 时等待到位反馈
        """
        values = [axis, direction, speed]
        return self.write_multiple_regs(
            CommandAddress.CONTINUOUS_COORD, values, wait_arrival=True, _async=_async
        )

    def jog_rpy(self, axis, direction, speed, _async=True):
        """
        RPY旋转

        Args:
            axis: 旋转轴 1-Roll, 2-Pitch, 3-Yaw
            direction: 旋转方向 0/1
            speed: 旋转速度 1-100
            _async: 默认 True（对齐 pymycobot）；False 时等待到位反馈
        """
        values = [axis, direction, speed]
        return self.write_multiple_regs(
            CommandAddress.RPY_ROTATION, values, wait_arrival=True, _async=_async
        )

    def jog_increment_angle(self, joint, step_angle, speed, _async=False):
        """
        角度步进

        Args:
            joint: 关节号 1-6
            step_angle: 步进角度（度）
            _async: True 只发送不等待到位，返回 1
        """
        values = [joint, _encode_angle(step_angle), speed]
        return self.write_multiple_regs(
            CommandAddress.STEP_ANGLE, values, wait_arrival=True, _async=_async
        )

    def jog_increment_coord(self, axis, step_value, speed, _async=False):
        """
        坐标步进

        Args:
            axis: 坐标轴 1-6
            step_value: 步进值 (x,y,z单位mm; rx,ry,rz单位度)
            _async: True 只发送不等待到位，返回 1
        """
        values = [axis, _encode_coord_value(axis, step_value), speed]
        return self.write_multiple_regs(
            CommandAddress.STEP_COORD, values, wait_arrival=True, _async=_async
        )

    # ==================== 轨迹 ====================

    def drag_teach_save(self):
        """轨迹录制（拖动示教开始记录）"""
        return self.write_multiple_regs(CommandAddress.TRAJECTORY_RECORD, [])

    def drag_teach_execute(self):
        """轨迹播放（执行一次录制轨迹），等待到位反馈"""
        return self.write_multiple_regs(
            CommandAddress.TRAJECTORY_PLAY, [], wait_arrival=True
        )

    def drag_teach_pause(self):
        """轨迹暂停"""
        return self.write_multiple_regs(CommandAddress.TRAJECTORY_PAUSE, [])

    def drag_teach_clean(self):
        """轨迹清除"""
        return self.write_multiple_regs(CommandAddress.TRAJECTORY_CLEAR, [])

    # ==================== 关节 / IO / 灯光 / 末端 ====================

    def set_motor_enable(self, joint, state):
        """
        设置关节使能状态

        Args:
            joint: 关节号 1-6, 254（所有关节）
            state: 0-放松, 1-使能
        """
        return self.write_multiple_regs(CommandAddress.MOTOR_ENABLE, [joint, state])

    def set_brake(self, joint, state):
        """
        设置关节刹车状态

        Args:
            joint: 关节号 1-6
            state: 0-释放, 1-刹车
        """
        return self.write_multiple_regs(CommandAddress.BRAKE_CONTROL, [joint, state])

    def set_base_io_output(self, pin_number, state):
        """
        设置底部IO状态

        Args:
            pin_number: 引脚号 1-12
            state: 0/1
        """
        return self.write_multiple_regs(
            CommandAddress.BASE_IO_OUTPUT, [pin_number, state]
        )

    def set_digital_output(self, pin_number, state):
        """
        设置末端IO状态

        Args:
            pin_number: 引脚号 1-2
            state: 0/1
        """
        return self.write_multiple_regs(
            CommandAddress.DIGITAL_IO_OUTPUT, [pin_number, state]
        )

    def set_color(self, r, g, b):
        """
        设置末端RGB颜色

        Args:
            r: 红色值 0-255
            g: 绿色值 0-255
            b: 蓝色值 0-255
        """
        return self.write_multiple_regs(CommandAddress.RGB_COLOR, [r, g, b])

    def tool_serial_write_data(self, command):
        """
        末端 485 发送数据（推断自 pymycobot tool_serial_write_data）

        Args:
            command: bytes / bytearray / list[int]，长度建议 1~45
        """
        data = bytes(command)
        values = []
        for i in range(0, len(data), 2):
            high = data[i]
            low = data[i + 1] if i + 1 < len(data) else 0
            values.append((high << 8) | low)
        if not values:
            values = [0]
        return self.write_multiple_regs(CommandAddress.TOOL_SERIAL_WRITE, values)

    def flash_tool_firmware(self, main_version, modified_version=0, _async=False):
        """
        末端固件烧录（推断自 pymycobot flash_tool_firmware）

        Args:
            main_version: 主次版本，如 '1.2' 或 1.2
            modified_version: 更正版本，默认 0
            _async: True 只下发命令；False 等待约 45s 后回读版本
        """
        main_int = int(float(main_version) * 10)
        resp = self.write_multiple_regs(
            CommandAddress.FLASH_TOOL_FIRMWARE, [main_int, modified_version]
        )
        if resp == -1 or _async:
            return resp

        logger.info("Firmware burning in progress, waiting about 45 seconds...")
        time.sleep(45)
        for _ in range(5):
            tool_main = self.get_atom_version()
            tool_modify = self.get_tool_modify_version()
            if tool_main != -1 and tool_modify != -1:
                version_str = f"v{tool_main}.{tool_modify}"
                logger.info("Current firmware version: %s", version_str)
                return version_str
            time.sleep(1)
        logger.warning("Burning complete, but failed to read tool version")
        return -1
