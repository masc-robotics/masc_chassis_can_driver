# MASC 底盘 ROS 驱动 API

MASC 是多机协同（苏州）有限公司的英文名。

`masc_chassis_ros_driver` 是 MASC 底盘 CAN SDK 的 ROS 通讯驱动节点。同时支持
ROS1 和 ROS2，外部安装、编译和基础启动方式见上层
[`README.md`](../README.md)。

本文档只说明 ROS API、话题、服务和参数配置。

## 节点

默认 launch 中节点名为：

```text
masc_chassis
```

驱动内部使用私有话题和服务名，例如 `~/odom`、`~/chassis_status`。默认节点名下实际话题
路径为 `/masc_chassis/odom`、`/masc_chassis/chassis_status`。

## 发布的话题

| 话题 | 类型 | 默认检查频率 | 说明 |
|---|---|---:|---|
| `/masc_chassis/odom` | `nav_msgs/Odometry` | `100 Hz` | 基于 CAN 运动反馈积分的里程计 |
| `/masc_chassis/chassis_status` | `masc_chassis_msgs/ChassisStatus` | `10 Hz` | 底盘状态、运动模式、故障原始值 |
| `/masc_chassis/bms_status` | `masc_chassis_msgs/BmsStatus` | `1 Hz` | BMS/电池状态 |
| `/masc_chassis/comm_status` | `masc_chassis_msgs/CommStatus` | `1 Hz` | CAN SDK 连接状态、错误计数、版本信息 |
| `/masc_chassis/drive_motors` | `masc_chassis_msgs/DriveMotorArray` | `50 Hz` | 驱动轮速度、电流、位置 |
| `/masc_chassis/drive_motor_status` | `masc_chassis_msgs/DriveMotorStatusArray` | `10 Hz` | 驱动轮温度、驱动器故障 |
| `/masc_chassis/servo_motors` | `masc_chassis_msgs/ServoMotorArray` | `50 Hz` | 舵机角度、电流、标定状态 |
| `/masc_chassis/servo_motor_status` | `masc_chassis_msgs/ServoMotorStatusArray` | `10 Hz` | 舵机温度、驱动器故障 |
| `/masc_chassis/can_frame_stats` | `masc_chassis_msgs/CanFrameStatsArray` | `1 Hz` | 各 CAN ID 接收频率和解析统计 |

如果修改节点名或 namespace，实际话题路径会随 ROS 命名空间规则变化。

反馈类话题使用“新数据触发发布”策略：CAN SDK callback 更新缓存时递增内部 sequence，
ROS timer 只按配置频率检查缓存；如果 sequence 没有变化，就不重复发布旧数据。因此
`publish_rate.*_hz` 是最高检查频率，不保证高于实际 CAN 接收频率。例如 `odom_hz=100`
但 `motion_control_feedback (0x200)` 实际为 50 Hz 时，`/masc_chassis/odom` 最多约 50 Hz。
`comm_status` 和 `can_frame_stats` 属于通讯诊断状态，仍按配置频率周期发布。
`can_frame_stats.stats[].frequency` 由 SDK 按 CAN ID 接收间隔计算，并经过简单低通平滑；
它表示 CAN 接收频率，不表示 ROS topic 发布频率。

## 订阅的话题

| 话题 | 类型 | 说明 |
|---|---|---|
| `/cmd_vel` | `geometry_msgs/Twist` / `geometry_msgs/TwistStamped` | 底盘速度命令，默认 launch 将私有 `~/cmd_vel` 重映射到该话题 |

`command.stamped_control=false` 时订阅 `geometry_msgs/Twist`；
`command.stamped_control=true` 时订阅 `geometry_msgs/TwistStamped`，并使用其中的
`twist` 字段作为底盘速度命令。`cmd_vel` 只更新最新命令和接收时间，timeout 按驱动收到
消息的时间计算。驱动通过 command timer 周期调用 `sdk.SetMotionCommand()`，默认周期为
`20 ms`。如果命令超过 `command.timeout_ms` 未更新，驱动会继续发送零目标。

## 服务话题

| 服务 | 类型 | 说明 |
|---|---|---|
| `/masc_chassis/set_motion_mode` | `masc_chassis_msgs/SetMotionMode` | 切换运动模式 |
| `/masc_chassis/clear_fault` | `masc_chassis_msgs/ClearFault` | 清除指定故障 |
| `/masc_chassis/calibrate_servo` | `masc_chassis_msgs/CalibrateServo` | 触发固件舵机自动标定 |

服务在未连接 CAN 时返回 `success=false`。连接正常且 SDK 写入命令成功时返回
`success=true`。服务响应只表示驱动是否发送了请求，执行结果需要通过反馈话题观察。

ROS2 调用示例：

```bash
ros2 service call /masc_chassis/set_motion_mode \
  masc_chassis_msgs/srv/SetMotionMode "{motion_mode: 1}"

ros2 service call /masc_chassis/clear_fault \
  masc_chassis_msgs/srv/ClearFault "{fault_id: 0}"

ros2 service call /masc_chassis/calibrate_servo \
  masc_chassis_msgs/srv/CalibrateServo "{servo_id: 0}"
```

ROS1 调用示例：

```bash
rosservice call /masc_chassis/set_motion_mode "motion_mode: 1"
rosservice call /masc_chassis/clear_fault "fault_id: 0"
rosservice call /masc_chassis/calibrate_servo "servo_id: 0"
```

## 运动模式

`SetMotionMode.motion_mode` 使用 `masc_chassis_msgs/SetMotionMode` 中的常量：

| 值 | 名称 | 说明 |
|---|---|---|
| `0` | `MOTION_MODE_PARK` | 停车 |
| `1` | `MOTION_MODE_FOUR_WHEEL_STEER` | 四轮转向 |
| `2` | `MOTION_MODE_ACKERMANN` | 阿克曼 |
| `3` | `MOTION_MODE_SPIN` | 原地旋转 |
| `4` | `MOTION_MODE_LATERAL` | 横移 |
| `5` | `MOTION_MODE_DIAGONAL` | 斜移 |

## 消息映射

### 时间戳

SDK callback 进入 ROS driver 时立即调用 ROS `Now()` 打时间戳并写入 cache。发布 timer
使用 cache 中的时间作为 `header.stamp`，避免把发布周期延迟误认为数据接收时间。


### Odometry

`MotionFeedback` 只转换为 `nav_msgs/Odometry`，不额外发布运动反馈 topic。

`odom.publish_tf=true` 时，驱动同时发布 `odom.frame_id -> odom.child_frame_id` 的 TF。

### ServoMotor

SDK 中舵机角度按 degree 解析，ROS 话题 `ServoMotor.angle` 发布为 rad。

### BmsStatus

CAN SDK 缺失的 BMS 字段使用默认值 `0`。`battery_fault == 0` 时发布
`BMS_HEALTH_GOOD`，非 0 时发布 `BMS_HEALTH_UNSPEC_FAILURE`，BMS feedback 超时后发布
`BMS_HEALTH_TIMEOUT`。

## 参数设置

参数文件：

* ROS1：`config/ros1/driver_params.yaml`
* ROS2：`config/ros2/driver_params.yaml`

ROS1 参数文件使用普通 YAML，驱动会把参数名里的 `.` 转换为 `/`，例如
`can.interface_name` 对应 `can/interface_name`。

ROS2 参数文件使用：

```yaml
/**:
  ros__parameters:
```

### CAN 参数

| 参数 | 默认值 | 说明 |
|---|---:|---|
| `can.interface_name` | `can0` | SocketCAN 接口名 |
| `can.bitrate` | `500000` | CAN bitrate，系统 CAN 网口仍需提前配置 |
| `can.expected_protocol_version` | `10` | 期望底盘协议版本 |
| `can.connect_timeout_ms` | `1000` | 连接和版本握手超时 |
| `can.auto_reconnect` | `true` | 连接断开后是否自动重连 |
| `can.reconnect_period_ms` | `1000` | 重连间隔 |

### 命令参数

| 参数 | 默认值 | 说明 |
|---|---:|---|
| `command.period_ms` | `20` | 运动命令发送周期 |
| `command.timeout_ms` | `100` | `cmd_vel` 超时时间 |
| `command.stamped_control` | `false` | `false` 订阅 `geometry_msgs/Twist`，`true` 订阅 `geometry_msgs/TwistStamped` |
| `command.max_linear_x` | `0.3` | x 方向速度限幅，单位 `m/s` |
| `command.max_linear_y` | `0.3` | y 方向速度限幅，单位 `m/s` |
| `command.max_angular_z` | `0.35` | z 轴角速度限幅，单位 `rad/s` |
| `command.max_steering_angle` | `0.6` | 预留转向角限幅，单位 `rad` |

### 里程计参数

| 参数 | 默认值 | 说明 |
|---|---:|---|
| `odom.frame_id` | `odom` | odom frame |
| `odom.child_frame_id` | `base_link` | base frame |
| `odom.publish_tf` | `false` | 是否发布 `odom -> base_link` TF |
| `odom.linear_scale` | `1.0` | 里程计线速度比例 |
| `odom.angular_scale` | `1.0` | 里程计角速度比例 |

### 发布频率参数

以下参数表示 timer 检查频率。反馈类 topic 只有在对应 CAN 数据 sequence 更新后才发布，
实际发布频率不会超过 CAN 数据更新频率。

| 参数 | 默认值 | 说明 |
|---|---:|---|
| `publish_rate.odom_hz` | `100.0` | odom 最高检查频率 |
| `publish_rate.chassis_status_hz` | `10.0` | chassis status 最高检查频率 |
| `publish_rate.motor_hz` | `50.0` | 电机实时反馈最高检查频率 |
| `publish_rate.motor_status_hz` | `10.0` | 电机状态最高检查频率 |
| `publish_rate.bms_hz` | `1.0` | BMS 最高检查频率 |
| `publish_rate.comm_hz` | `1.0` | 通讯状态发布频率 |
| `publish_rate.frame_stats_hz` | `1.0` | CAN 帧统计发布频率 |

### 数据时效参数

| 参数 | 默认值 | 说明 |
|---|---:|---|
| `freshness.motion_feedback_timeout_ms` | `200` | motion feedback 超时判定 |
| `freshness.system_feedback_timeout_ms` | `500` | system/motion mode feedback 超时判定 |
| `freshness.bms_feedback_timeout_ms` | `2500` | BMS feedback 超时判定 |

## 调试接口

查看通讯状态：

```bash
ros2 topic echo /masc_chassis/comm_status
```

查看底盘状态：

```bash
ros2 topic echo /masc_chassis/chassis_status
```

查看 CAN 接收统计：

```bash
ros2 topic echo /masc_chassis/can_frame_stats
```

无 CAN 设备或接口未配置时，节点仍可启动，`comm_status.comm_state` 会显示未连接或连接中。
