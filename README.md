# RMMotorAncient

RoboMaster CAN 电机驱动，支持旧版 GM6020 电压控制（0x1FF / 0x2FF，±30000）和 M2006 / M3508 电流控制。 / RoboMaster CAN driver for legacy GM6020 voltage control (0x1FF / 0x2FF, ±30000) and M2006 / M3508 current control.

## 1. 模块作用 / Purpose

`RMMotorAncient` 实现 XRobot 的 `Motor` 接口。直接传入物理 CAN 总线，驱动会根据 `feedback_id` 为旧版 GM6020 选择电压控制帧。电机 ID 1–4 使用 `0x1FF`，ID 5–7 使用 `0x2FF`。

`RMMotorAncient` implements the XRobot `Motor` interface. Pass the physical CAN bus directly. The driver uses `feedback_id` to select the voltage frame for legacy GM6020 motors. Motor IDs 1–4 use `0x1FF` and IDs 5–7 use `0x2FF`.

### CAN 帧映射 / CAN frame mapping

| 型号 / Model | 反馈 ID / Feedback ID | 控制 ID / Control ID | 控制量 / Command | 指令范围 / Range |
| --- | --- | --- | --- | --- |
| GM6020 | `0x205`–`0x208` | `0x1FF` | 电压 / Voltage | ±30000 |
| GM6020 | `0x209`–`0x20B` | `0x2FF` | 电压 / Voltage | ±30000 |
| M2006 | `0x201`–`0x204` | `0x200` | 电流 / Current | ±10000 |
| M2006 | `0x205`–`0x208` | `0x1FF` | 电流 / Current | ±10000 |
| M3508 | `0x201`–`0x204` | `0x200` | 电流 / Current | ±16384 |
| M3508 | `0x205`–`0x208` | `0x1FF` | 电流 / Current | ±16384 |

同一条总线上，每台电机的反馈 ID 必须唯一。GM6020 的 ID 1–4 与 M2006 / M3508 扩展组共用 `0x1FF`。每帧按反馈 ID 递增排列，每个槽位存放一个大端有符号 16 位整数。`0x2FF` 的字节 0–1、2–3、4–5 分别对应 `0x209`、`0x20A`、`0x20B`，字节 6–7 保持为零。超出表中范围的型号和 ID 组合不会注册反馈或发送指令。

Each motor on a bus needs a unique feedback ID. GM6020 IDs 1–4 share `0x1FF` with the upper M2006 / M3508 group. Each frame holds signed 16-bit big-endian values in ascending feedback ID order. In `0x2FF`, bytes 0–1, 2–3 and 4–5 correspond to `0x209`, `0x20A` and `0x20B` respectively. Bytes 6–7 stay zero. Unsupported model and ID combinations neither register a receiver nor send commands.

**每个周期都要更新组内所有电机。** 使用同一个 `LibXR::CAN` 对象和同一个控制 ID 的实例共享一帧。每台电机都调用过 `Control()`、`Relax()` 或 `Disable()` 后，驱动才发送这一帧。

**Update every motor in the group each cycle.** Instances with the same `LibXR::CAN` object and control ID share a frame. The driver sends it once every motor in that group has received a call to `Control()`, `Relax()` or `Disable()`.

### 控制接口 / Control

| `MotorCmd::mode` | 归一化输入 / Normalized input |
| --- | --- |
| `MODE_TORQUE` | `torque / reduction_ratio / Kt / Imax` |
| `MODE_CURRENT` | `velocity` |

驱动将输入限制在 `[-1, 1]`。**GM6020 在两种模式下都只输出电压**，例如 `MODE_CURRENT` 下的 `velocity = 0.5` 在正向时对应 `+15000`。力矩请求用于计算电压比例，实际力矩仍由反馈电流估算。其他模式会被忽略。

The driver clamps the input to `[-1, 1]`. **Both modes send voltage commands to GM6020 motors.** For example, `velocity = 0.5` in `MODE_CURRENT` produces `+15000` with `reverse = false`. A torque request determines the voltage fraction. The driver estimates actual torque from measured current. It ignores other modes.

| 型号 / Model | 力矩常数 / Kt (N·m/A) | 电流换算基准 / Imax (A) |
| --- | ---: | ---: |
| M2006 | 0.005 | 10 |
| M3508 | 0.0156224 | 20 |
| GM6020 | 0.741 | 3 |

`Relax()` 和 `Disable()` 将本机槽位置零。反馈温度超过 75 °C 时，驱动将输出置零并记录警告。`Enable()`、`ClearError()` 和 `SaveZeroPoint()` 为空实现。另可直接调用 `TorqueControl(torque, reduction_ratio)` 和 `GetOmega()`。

`Relax()` and `Disable()` write zero to the motor's slot. Above 75 °C the driver sets output to zero and logs a warning. `Enable()`, `ClearError()` and `SaveZeroPoint()` are no-ops. The driver also exposes `TorqueControl(torque, reduction_ratio)` and `GetOmega()`.

### 反馈 / Feedback

`Update()` 从 LibXR 的 `LatestSnapshot` 读取最新反馈。编码器原始读数按 `raw / 8192 × 2π` 换算为单圈角度（rad），驱动不做零点补偿。需要校准时由上层处理。连续超过 255 次更新未收到新反馈时返回 `ErrorCode::NO_RESPONSE`。

`Update()` reads the latest frame from LibXR's `LatestSnapshot`. It converts the encoder reading to a single-turn angle in radians using `raw / 8192 × 2π`. Apply any zero offset in the application. After more than 255 consecutive updates without fresh feedback, it returns `ErrorCode::NO_RESPONSE`.

| 字段 / Field | 含义 / Meaning |
| --- | --- |
| `position`, `abs_angle` | 单圈角度 / Single-turn angle (rad) |
| `velocity`, `omega` | 转速 / Speed (rpm, rad/s) |
| `torque` | 估算力矩 / Estimated torque (N·m) |
| `temp` | 温度 / Temperature (°C) |
| `state` | 收到反馈后置 1 / Set to 1 after receiving feedback |

## 2. 构造接口 / Constructor

```cpp
RMMotorAncient(LibXR::CAN& can_bus,
               const Param& param = {.model = RMMotorAncient::Model::MOTOR_M3508,
                                     .reverse = false,
                                     .feedback_id = 0x201});
```

- `can_bus` 传入 BSP 注册的 CAN 总线。Pass the CAN bus registered by the BSP.
- `model` 选择 `MOTOR_M2006`、`MOTOR_M3508` 或 `MOTOR_GM6020`。Select a model from `RMMotorAncient::Model`.
- `reverse = true` 将输出、反馈角度和转速取反，力矩仍按原始电流换算。This reverses the output, angle and speed while preserving the raw current sign for torque estimation.
- `feedback_id` 按第 1 节选择反馈 ID。Use the feedback ID from the table in section 1.

## 3. Topic

无 / None

## 4. 配置示例 / Configuration example

在 `xrobot.yaml` 中将 1 号和 5 号 GM6020 接入 `can1`，分别使用 `0x1FF` 和 `0x2FF` 的第一个槽位。

This `xrobot.yaml` example connects GM6020 motors 1 and 5 to `can1`. They use the first slot of `0x1FF` and `0x2FF` respectively.

```yaml
modules:
  - module: xiaoshuaijie/RMMotorAncient
    id: motor_steer_0
    args:
      - can_bus: can1
      - param:
          model: RMMotorAncient::Model::MOTOR_GM6020
          reverse: false
          feedback_id: 0x205
  - module: xiaoshuaijie/RMMotorAncient
    id: motor_steer_4
    args:
      - can_bus: can1
      - param:
          model: RMMotorAncient::Model::MOTOR_GM6020
          reverse: false
          feedback_id: 0x209
```

## 5. 依赖与硬件 / Dependencies and hardware

- `QDU-Robomaster/Motor` 提供统一电机接口。Provides the common motor interface.
- LibXR 提供 CAN 收发和反馈快照。Provides CAN transport and feedback snapshots.
- M2006、M3508 或旧版 GM6020 通过 BSP 注册的 CAN 总线连接。Connect the motors through a CAN bus registered with `XR_REGISTER`.
