# MASC Chassis ROS 2 Interfaces

MASC is the English company name of 多机协同（苏州）有限公司.

`masc_chassis_msgs` defines ROS 2 messages and services for the MASC chassis CAN driver.

The messages are aligned with upper-layer ROS driver outputs. Motion command/feedback and raw CAN
frames stay inside the CAN SDK or driver implementation instead of being exposed as ROS messages.

## Message Groups

| Group | Interfaces |
|---|---|
| One-shot services | `SetMotionMode`, `ClearFault`, `CalibrateServo` |
| Core feedback | `ChassisStatus` |
| BMS feedback | `BmsStatus` |
| Indexed feedback | `DriveMotor`, `DriveMotorArray`, `DriveMotorStatus`, `DriveMotorStatusArray`, `ServoMotor`, `ServoMotorArray`, `ServoMotorStatus`, `ServoMotorStatusArray` |
| Communication/debug | `CommStatus`, `CanFrameStats`, `CanFrameStatsArray` |

## Conventions

- Published ROS values use driver-facing units: `m`, `m/s`, `rad`, `rad/s`, `V`, `A`, `degC`.
- `ServoMotor.angle` is published in `rad`. The CAN SDK may decode `servo_feedback (0x271-0x278)`
  from the firmware/docx degree unit, and the ROS driver should convert it before publishing.
- `BmsStatus` is a unified power-system interface. CAN fills the available battery fields; missing
  values keep defaults, or are filled by serial protocol / upper-layer power manager.
- `ChassisStatus` is the runtime status interface: current motion mode, mode switching flag,
  display-level chassis state, raw chassis state bitfield, and chassis fault code.
- `CommStatus` is the CAN SDK communication interface: communication state, failure
  reason, transport counters, command timeout protection state, UUID, and version information.
- `index` is the protocol index computed from the CAN ID range. It is not a physical wheel/servo
  position.
- Fault fields are raw protocol values until the firmware fault bit definitions are finalized.
- One-shot commands use ROS services. The service response only reports whether the driver accepted
  and sent the request; protocol ACK/result confirmation should be handled by observing feedback.
- `CalibrateServo` starts firmware automatic calibration. The request does not provide a calibration
  value and does not set the current position as the zero point.
