# MASC 底盘 ROS 2 接口

MASC 是多机协同（苏州）有限公司的英文名。

`masc_chassis_msgs` 定义 MASC 底盘 CAN 驱动使用的 ROS 2 消息和服务接口。

这些接口面向上层 ROS 驱动输出。运动控制命令、运动反馈和原始 CAN 帧保留在 CAN SDK
或驱动内部，不作为 ROS 消息直接暴露。

## 消息分组

| 分组 | 接口 |
|---|---|
| 一次性控制服务 | `SetMotionMode`, `ClearFault`, `CalibrateServo` |
| 底盘核心反馈 | `ChassisStatus` |
| BMS 反馈 | `BmsStatus` |
| 电机反馈 | `DriveMotor`, `DriveMotorArray`, `DriveMotorStatus`, `DriveMotorStatusArray`, `ServoMotor`, `ServoMotorArray`, `ServoMotorStatus`, `ServoMotorStatusArray` |
| 通讯/调试 | `CommStatus`, `CanFrameStats`, `CanFrameStatsArray` |

## 接口约定

- ROS 发布的数据使用驱动对外单位：`m`, `m/s`, `rad`, `rad/s`, `V`, `A`, `degC`。
- `ServoMotor.angle` 使用弧度 `rad` 发布。CAN SDK 可以按固件/docx 中
  `servo_feedback (0x271-0x278)` 的 degree 单位解析，上层 ROS 驱动发布前转换为 rad。
- `BmsStatus` 是统一的电源系统接口。CAN 协议填充当前可获得的电池字段；缺失字段保持默认值，
  或由串口协议/上层电源管理模块补齐。
- `ChassisStatus` 表示底盘运行状态，包括当前运动模式、模式切换状态、用于显示的底盘状态、
  原始底盘状态 bitfield 和底盘故障码。
- `CommStatus` 表示 CAN SDK 通讯状态，包括通讯状态、失败原因、传输计数、运动命令超时保护状态、
  底盘 UUID 和版本信息。
- `index` 是根据 CAN ID 范围计算出的协议索引，不代表具体物理轮位或舵机安装位置。
- 故障字段在固件故障 bit 定义最终确认前，均按协议原始值发布。
- 一次性控制命令使用 ROS service。service response 只表示驱动是否接收并发送请求；
  协议执行结果或 ACK 确认应通过反馈消息观察。
- `CalibrateServo` 触发固件自动标定流程。请求里不传入标定值，也不会把当前角度设置为零点。

## 推荐发布方式

建议上层驱动按数据类型单独发布 topic，避免使用聚合大消息：

| Topic 建议 | 消息类型 | 说明 |
|---|---|---|
| `/chassis_status` | `ChassisStatus` | 底盘运行状态 |
| `/bms_status` | `BmsStatus` | 电池/BMS 状态 |
| `/drive_motors` | `DriveMotorArray` | 驱动电机实时反馈 |
| `/drive_motor_status` | `DriveMotorStatusArray` | 驱动电机温度和故障 |
| `/servo_motors` | `ServoMotorArray` | 舵机实时反馈 |
| `/servo_motor_status` | `ServoMotorStatusArray` | 舵机电机温度和故障 |
| `/comm_status` | `CommStatus` | CAN 通讯状态 |
| `/can_frame_stats` | `CanFrameStatsArray` | 各 CAN ID 接收和解析统计 |

`CanFrameStatsArray` 建议低频发布，例如 `1-2 Hz`，主要用于现场调试和诊断。
