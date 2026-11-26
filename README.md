# MycobotPro450 Modbus

MyCobot Pro 450 的 Modbus RTU 客户端库，基于串口通信，提供底层协议封装与高层机器人控制接口。

本项目从 `elephant-pytest` 自动化仓库中拆分而来，便于独立版本管理、测试与复用。

## 功能概览

- 基于 Modbus RTU（功能码 `0x03` 读寄存器、`0x10` 写多寄存器）
- 线程安全的串口收发与 CRC16 校验
- `Pro450` 高层 API：状态查询、运动控制、限位/速度、轨迹、IO、末端 485 与固件烧录等
- 运动指令支持 `0x5B` 到位反馈与 `_async`
- 可选 `debug` 帧日志（发送/接收原始 hex）

## 包结构

```text
mycobotpro450_modbus/
  __init__.py   # 对外导出：Pro450、ModbusRTU、CommandAddress
  modbus.py     # Modbus RTU 传输层（串口、CRC、读写）
  address.py    # 寄存器 / 指令地址常量
  pro450.py     # Pro450 高层机器人接口
```

推荐从包根导入：

```python
from mycobotpro450_modbus import Pro450, ModbusRTU, CommandAddress
```

## 环境要求

- Python >= 3.10
- 依赖：`pyserial>=3.5`

## 安装

开发模式安装（含测试依赖）：

```powershell
pip install -e .[dev]
```

仅安装运行依赖：

```powershell
pip install -e .
```

## 快速开始

```python
from mycobotpro450_modbus import Pro450

robot = Pro450("COM10", baudrate=115200)
try:
    print(robot.get_system_version())
    print(robot.get_angles())
    robot.power_on()
    robot.set_fresh_mode(0)
    robot.send_angles([0, 0, 0, 0, 0, 0], speed=20)
finally:
    robot.close()
```

也可用上下文管理器自动关闭串口：

```python
with Pro450("COM10", baudrate=115200) as robot:
    print(robot.is_power_on())
```

完整示例见 `examples/basic_usage.py`。

## 构造参数

`Pro450` / `ModbusRTU` 共用以下参数：

| 参数 | 默认值 | 说明 |
|------|--------|------|
| `port` | 必填 | 串口名，如 `COM10`、`/dev/ttyUSB0` |
| `baudrate` | `115200` | 波特率 |
| `slave` | `0x2D` | Modbus 从站地址 |
| `timeout` | `5` | 普通读写超时（秒） |
| `motion_timeout` | `300` | 运动到位（`0x5B`）等待超时（秒） |
| `debug` | `False` | 是否输出 SEND/RECV 帧日志 |

## 调试日志

将 `debug=True` 后，库会通过标准 `logging` 输出带本地时间戳与字节长度的收发帧：

```python
robot = Pro450("COM10", baudrate=115200, debug=True)
```

无响应/超时：读/写接口统一返回 `-1`（`debug=True` 时仍记 ERROR 日志，不再抛超时异常）。  
响应过短、CRC 错误等仍会抛出异常。

## 运动到位反馈（0x5B）

运动类指令会先收到标准 Modbus `0x10` 写应答，再收到 `0x005B` 到位反馈帧。库会解析第二层反馈并返回状态码（对齐 pymycobot：`0` 表示成功）。

- `_async=False`（默认，jog 除外）：阻塞等到位，返回状态码
- `_async=True`：只发送指令，立即返回 `1`
- `jog_angle` / `jog_coord` / `jog_rpy` 默认 `_async=True`

```python
status = robot.send_angles([0, 0, 0, 0, 0, 0], 20)  # 等到位，返回 0
robot.send_angles([0, 0, 0, 0, 0, 0], 20, _async=True)  # 不等待，返回 1
```

## 主要接口说明

### 版本与型号

| 方法 | 说明 |
|------|------|
| `get_system_version()` | 主控版本号 |
| `get_system_modify_version()` | 主控更正版本号 |
| `get_robot_type()` | 机器人型号 |
| `get_atom_version()` | 末端版本号 |
| `get_tool_modify_version()` | 末端更正版本号 |

### 模式与通信

| 方法 | 说明 |
|------|------|
| `get_fresh_mode()` / `set_fresh_mode(mode)` | 插补 `0` / 刷新 `1` |
| `get_control_mode()` / `set_control_mode(mode)` | 位置 `0` / 力矩 `1` |
| `is_free_mode()` / `set_free_mode(mode)` | 自由模式 |
| `get_communication_mode()` / `set_communication_mode(mode)` | socket `0` / 485 `1` |
| `get_debug_state()` / `set_debug_state(state)` | debug 日志位掩码 `0~7` |

### 状态读取

| 方法 | 说明 |
|------|------|
| `is_power_on()` | 是否上电 |
| `get_error_information()` | 运动报警信息 |
| `get_robot_status()` | 运动相关状态（20 寄存器） |
| `get_motors_run_err()` | 电机运动中报错（6 关节） |
| `get_comm_error_counts(joint_id=None)` | 通信异常次数 |
| `get_angles()` / `get_coords()` | 关节角 / 末端位姿 |
| `is_motor_pause()` / `is_moving()` | 暂停 / 运动中 |
| `is_in_position(data, mode=0)` | 传入目标判断是否到位（0 角度 / 1 坐标） |
| `get_encoders()` / `get_zero_pos()` | 编码器 / 零位编码器（int32×6） |
| `is_init_calibration()` | 零位校准状态 |
| `get_joint_min_angles()` / `get_joint_max_angles()` | 全关节限位 |
| `get_joint_min_angle(id)` / `get_joint_max_angle(id)` | 单关节限位 |
| `get_max_speed(mode=None)` / `get_max_acc(mode=None)` | 最大速度 / 加速度 |
| `get_digital_input()` | 末端 IO（4 路） |
| `get_base_io_input(pin_no=None)` | 底座 IO（12 路或单路） |
| `get_servos_speed()` / `get_servos_current()` / `get_servos_status()` | 伺服速度 / 电流 / 状态 |
| `get_motor_temps()` | 关节驱动板温度 |

### 系统与安全

| 方法 | 说明 |
|------|------|
| `power_on()` / `power_off()` | 上电 / 掉电 |
| `clear_error_information()` | 清除运动报错 |
| `over_limit_return_zero()` | 超限回零（仅插补模式） |
| `servo_restore(joint=254)` | 清除电机报错 |
| `set_servo_calibration(joint)` / `set_servos_calibration()` | 零位校准 |
| `set_joint_min_angle` / `set_joint_max_angle` | 设置关节限位 |
| `set_max_speed(mode, v)` / `set_max_acc(mode, a)` | 设置最大速度 / 加速度 |
| `pause` / `resume` / `stop` | 暂停 / 继续 / 停止 |

### 运动控制

| 方法 | 说明 |
|------|------|
| `send_angle` / `send_angles` | 关节运动（支持 `_async`） |
| `send_coord` / `send_coords` | 坐标运动（支持 `_async`） |
| `jog_angle` / `jog_coord` / `jog_rpy` | 持续运动（默认 `_async=True`） |
| `jog_increment_angle` / `jog_increment_coord` | 步进运动 |

单位约定：关节角与 rx/ry/rz 为度，x/y/z 为毫米，`speed` 通常 `1~100`。

### 轨迹

| 方法 | 说明 |
|------|------|
| `drag_teach_save()` | 轨迹录制 |
| `drag_teach_execute()` | 轨迹播放（等到位） |
| `drag_teach_pause()` | 轨迹暂停 |
| `drag_teach_clean()` | 轨迹清除 |

### IO、灯光与末端

| 方法 | 说明 |
|------|------|
| `set_motor_enable` / `set_brake` | 使能 / 刹车 |
| `set_base_io_output` / `set_digital_output` | 底座 / 末端 IO 输出 |
| `set_color(r, g, b)` | 末端 RGB |
| `tool_serial_write_data(command)` | 末端 485 发送 |
| `flash_tool_firmware(main_version, modified_version=0, _async=False)` | 末端固件烧录 |

### 底层与常量

- `ModbusRTU`：`read_reg` / `write_multiple_regs` / `send` / `crc16`
- `CommandAddress`：全部寄存器地址常量（见 `address.py`）

## 测试

```powershell
pytest
```

## 版本管理

发布版本建议使用 Git tag：

```text
v1.0.2
v1.0.3
```
