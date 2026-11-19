class CommandAddress:
    """指令地址常量类（寄存器地址与协议文档十进制值对应）"""

    # ---------- 版本 / 型号 ----------
    SYSTEM_MODIFY_VERSION = 0x0001  # 主控更正版本号
    SYSTEM_VERSION = 0x0002  # 主控版本号
    ROBOT_TYPE = 0x0003  # 机器人型号
    TOOL_MODIFY_VERSION = 0x0006  # 末端更正版本号
    ATOM_VERSION = 0x0009  # 末端版本号

    # ---------- 系统控制 ----------
    RETURN_TO_ZERO = 0x0004  # 超限回零
    CLEAR_MOTION_ERROR = 0x0008  # 清除运动报错
    RGB_COLOR = 0x000C  # RGB 颜色控制
    POWER_ON = 0x0010  # 机器人上电
    POWER_OFF = 0x0011  # 机器人掉电
    POWER_STATUS = 0x0012  # 上电状态
    MOTOR_ENABLE = 0x0013  # 关节使能状态
    SET_FRESH_MODE = 0x0016  # 设置运动模式（插补/刷新）
    FRESH_MODE = 0x0017  # 读取运动模式（插补/刷新）
    BRAKE_CONTROL = 0x0019  # 关节刹车状态
    SET_FREE_MODE = 0x001A  # 设置自由模式
    FREE_MODE = 0x001B  # 读取自由模式
    SET_CONTROL_MODE = 0x001E  # 设置力矩/位置模式
    CONTROL_MODE = 0x001F  # 读取力矩/位置模式

    # ---------- 运动状态 / 位姿 ----------
    ANGLES = 0x0020  # 全关节角度
    SINGLE_ANGLE = 0x0021  # 单关节控制
    MULTIPLE_ANGLES = 0x0022  # 多关节控制
    COORDS = 0x0023  # 坐标系坐标
    SINGLE_COORD = 0x0024  # 单坐标控制
    MULTIPLE_COORDS = 0x0025  # 多坐标控制
    PAUSE_MOTION = 0x0026  # 运动暂停
    MOTOR_PAUSE = 0x0027  # 运动暂停状态
    RESUME_MOTION = 0x0028  # 运动继续
    STOP_MOTION = 0x0029  # 运动停止
    IS_IN_POSITION = 0x002A  # 到位状态
    IS_MOVING = 0x002B  # 运动状态
    CONTINUOUS_JOINT = 0x0030  # 关节持续运动
    CONTINUOUS_COORD = 0x0032  # 坐标持续运动
    STEP_ANGLE = 0x0033  # 角度步进
    STEP_COORD = 0x0034  # 坐标步进

    # ---------- 速度 / 加速度 / 编码器 / 限位 ----------
    GET_MAX_SPEED = 0x0040  # 读取角度/坐标最大运行速度
    SET_MAX_SPEED = 0x0041  # 设置角度/坐标最大运行速度
    GET_MAX_ACC = 0x0042  # 读取角度/坐标最大加速度
    SET_MAX_ACC = 0x0043  # 设置角度/坐标最大加速度
    ENCODERS = 0x003D  # 全关节编码器值
    JOINT_MIN_ANGLES = 0x004A  # 全关节最小限位
    JOINT_MAX_ANGLES = 0x004B  # 全关节最大限位
    # 写限位：按协议文档十进制 76=最大、77=最小
    SET_JOINT_MAX_ANGLE = 0x004C  # 设置单关节最大限位
    SET_JOINT_MIN_ANGLE = 0x004D  # 设置单关节最小限位
    SET_SERVO_CALIBRATION = 0x0054  # 单关节零位校准
    ZERO_POS = 0x0059  # 零位编码器值
    INIT_CALIBRATION = 0x005A  # 零位校准状态
    ARRIVAL_FEEDBACK = 0x005B  # 到位反馈（运动第二层返回）

    # ---------- IO / 调试 / 通信 ----------
    DIGITAL_IO_OUTPUT = 0x0061  # 末端 IO 控制
    FLASH_TOOL_FIRMWARE = 0x0064  # 末端固件烧录
    SET_DEBUG_STATE = 0x0068  # 设置 debug 日志模式
    DEBUG_STATE = 0x0069  # 读取 debug 模式
    SET_COMMUNICATION_MODE = 0x006A  # 设置通信模式
    COMMUNICATION_MODE = 0x006B  # 读取通信模式
    DIGITAL_IO_INPUT = 0x007B  # 末端 IO 状态（输入/按钮）
    ERROR_INFO = 0x0007  # 运动报警
    TRAJECTORY_RECORD = 0x0070  # 轨迹录制
    TRAJECTORY_PLAY = 0x0071  # 轨迹播放
    TRAJECTORY_PAUSE = 0x0072  # 轨迹暂停
    TRAJECTORY_CLEAR = 0x0073  # 轨迹清除

    # ---------- 伺服 / 电机 / 底座 ----------
    MOTORS_RUN_ERR = 0x009C  # 电机运动中报错
    BASE_IO_OUTPUT = 0x00A0  # 底部 IO 控制
    BASE_IO_INPUT = 0x00A1  # 底部 IO 状态
    ROBOT_STATUS = 0x00A2  # 运动相关状态
    COMM_ERROR_COUNTS = 0x00A3  # 通信异常次数
    TOOL_SERIAL_WRITE = 0x00B5  # 末端 485 设备控制
    SERVOS_SPEED = 0x00E1  # 伺服速度
    SERVOS_CURRENT = 0x00E2  # 伺服电流
    SERVOS_STATUS = 0x00E4  # 伺服状态
    MOTOR_TEMPS = 0x00E5  # 关节驱动板温度
    CLEAR_MOTOR_ERROR = 0x00E7  # 清除电机报错
    RPY_ROTATION = 0x00F5  # RPY 旋转
