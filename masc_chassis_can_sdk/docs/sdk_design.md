# MASC Chassis CAN SDK Design

MASC is the English company name of 多机协同（苏州）有限公司.

## Scope

This document defines the first SDK implementation boundary for MASC Chassis CAN V10.

The SDK follows the API documents in:

```text
/home/owen/workspaces/lingao_ros2_ws/.dev/masc_chassis/can_apis
```

`protocol_design_draft.md` is treated as a future protocol reference only. It is not the implementation source for SDK v0.1.

## Fixed Decisions

| Item | SDK v0.1 decision |
|---|---|
| Protocol version | MASC Chassis CAN V10 |
| CAN frame type | CAN 2.0A standard frame, 11-bit identifier |
| CAN FD | Not used |
| Bitrate | Default `500 kbit/s` |
| Data length | CAN 2.0A payload up to 8 Byte; actual DLC follows each CAN ID |
| Reserved bytes | Bytes outside the source DLC are not transmitted and have no SDK semantics |
| Byte order | Little-Endian |
| Units | SDK public API uses `m/s`, `rad/s`, `rad`, `deg`, `V`, `A`, `degC`; CAN payload `angular_z` uses `deg/s` and is converted at the protocol boundary; servo angle uses `deg` |
| Application CRC | Not used |
| Rolling counter | Not used |
| ACK handling | Not handled by SDK v0.1 |
| CAN connection | SDK exposes connect/config/disconnect APIs, but does not actively reconnect |
| Connection success | Socket is open and a valid `system_version_feedback (0x205)` frame has been received |
| `motion_control_cmd (0x100)` command timeout | SDK performs local motion-command timeout protection |
| Fault definition | Raw values only; no fault enum/text mapping yet |
| Wheel/servo mapping | Use protocol index / CAN ID order only |
| Reserved feedback | Reserve extension points for future decoded feedback interfaces |
| Raw frame API | Provide diagnostics-only raw receive callback and raw single-frame send |
| Binary packaging | No `.so` packaging requirement for v0.1 |
| Coding style | Follow `masc_chassis_can_sdk/.clang-format` and `masc_chassis_can_sdk/.clang-tidy` |

## Protocol Boundary

SDK v0.1 implements frame packing/unpacking for the current V10 protocol frames:

| Group | Protocol frame |
|---|---|
| Control | `motion_control_cmd (0x100)`, `tow_mode_control_cmd (0x101)`, `motion_mode_switch_cmd (0x110)`, `fault_clear_cmd (0x120)`, `servo_calibration_cmd (0x170)` |
| Motion/Core Feedback | `motion_control_feedback (0x200)`, `system_info_feedback (0x204)`, `system_version_feedback (0x205)`, `motion_mode_feedback (0x220)` |
| BMS Feedback | `bms_basic_feedback (0x206)`, `bms_fault_feedback (0x207)` |
| Power Wheel Feedback | `power_wheel_feedback (0x251-0x258)`, `power_wheel_driver_feedback (0x261-0x268)` |
| Servo Feedback | `servo_feedback (0x271-0x278)`, `servo_driver_feedback (0x281-0x288)` |
| Sensor/Operator Feedback | `imu_feedback (0x300)`, `rc_feedback (0x301)` |

Typed outgoing CAN frames are sent with the DLC defined by the source protocol.
`motion_mode_switch_cmd (0x110)` and `motion_mode_feedback (0x220)` are optional
chassis-type capabilities. SDK typed APIs should expose them only when
`system_version_feedback.chassis_type_version` is one of the currently defined
all-wheel-steer chassis values: `0x61`, `0x62`, or `0x63`.

Incoming frames should be accepted only when:

- CAN ID is supported by the SDK.
- DLC matches the source protocol definition for that CAN ID.
- Field decoding succeeds.

The current source protocol uses these DLC values:

| Protocol frame | DLC |
|---|---:|
| `motion_control_cmd (0x100)` | 8 |
| `tow_mode_control_cmd (0x101)` | 1 |
| `motion_mode_switch_cmd (0x110)` | 1 |
| `fault_clear_cmd (0x120)` | 2 |
| `servo_calibration_cmd (0x170)` | 2 |
| `motion_control_feedback (0x200)` | 8 |
| `system_info_feedback (0x204)` | 8 |
| `system_version_feedback (0x205)` | 8 |
| `bms_basic_feedback (0x206)`, `bms_fault_feedback (0x207)` | 8 |
| `motion_mode_feedback (0x220)` | 2 |
| `power_wheel_feedback (0x251-0x258)` | 8 |
| `power_wheel_driver_feedback (0x261-0x268)` | 8 |
| `servo_feedback (0x271-0x278)` | 5 |
| `servo_driver_feedback (0x281-0x288)` | 8 |
| `imu_feedback (0x300)` | 8 |
| `rc_feedback (0x301)` | 8 |

## Parser Reuse

The SDK should avoid one parser/data type per physical motor or servo.

Range CAN IDs must share one parser and one decoded data type per frame family:

| Protocol frame | Parser/data type | Index rule |
|---|---|---|
| `power_wheel_feedback (0x251-0x258)` | `PowerWheelFeedback` | `index = can_id - 0x251` |
| `power_wheel_driver_feedback (0x261-0x268)` | `PowerWheelDriverFeedback` | `index = can_id - 0x261` |
| `servo_feedback (0x271-0x278)` | `ServoFeedback` | `index = can_id - 0x271` |
| `servo_driver_feedback (0x281-0x288)` | `ServoDriverFeedback` | `index = can_id - 0x281` |

For example, the SDK should not define `Motor1Feedback`, `Motor2Feedback`, ..., `Motor5Feedback`.

If a chassis only has four power motors, it will normally publish only
`power_wheel_feedback (0x251-0x254)`; the SDK stores the received indexes and leaves the missing
indexes empty/stale.

Reserved or future feedback frames should be handled through explicit extension points later. SDK v0.1 should not invent decoded fields for undefined protocols.

## API Style

The SDK should expose generic protocol-level interfaces first. The public API should return decoded domain data, not raw binary payloads.

```cpp
struct CanConfig {
  std::string interface_name = "can0";
  int bitrate = 500000;
  uint8_t expected_protocol_version = 0x0A;
  int connect_timeout_ms = 1000;
};

bool Configure(const CanConfig& config);
bool Connect();
void Disconnect();
bool IsConnected() const;
std::optional<VersionInfo> GetVersionInfo() const;
bool IsMotionModeSwitchSupported() const;

bool SetMotionCommand(const MotionCommand& command);
bool SendMotionCommandOnce(const MotionCommand& command);
bool SendTowMode(bool enable);
bool SendMotionMode(MotionMode mode);
bool SendFaultClear(uint16_t fault_id);
bool SendCalibrateServo(uint16_t servo_id);
bool SendRawFrame(const CanFrame& frame);

std::optional<MotionFeedback> GetMotionFeedback() const;
std::optional<SystemFeedback> GetSystemFeedback() const;
std::optional<BmsBasicFeedback> GetBmsBasicFeedback() const;
std::optional<BmsFaultFeedback> GetBmsFaultFeedback() const;
std::optional<MotionModeFeedback> GetMotionModeFeedback() const;
std::optional<PowerWheelFeedback> GetPowerWheelFeedback(size_t index) const;
std::optional<ServoFeedback> GetServoFeedback(size_t index) const;
std::optional<PowerWheelDriverFeedback> GetPowerWheelDriverFeedback(size_t index) const;
std::optional<ServoDriverFeedback> GetServoDriverFeedback(size_t index) const;
std::optional<ImuFeedback> GetImuFeedback() const;
std::optional<RcFeedback> GetRcFeedback() const;
HealthSnapshot GetHealthSnapshot() const;
std::optional<FrameStats> GetFrameStats(uint16_t can_id) const;

void SetRawFrameCallback(std::function<void(const CanFrame&)> callback);
```

`SetMotionCommand()` updates the latest commanded motion target owned by the SDK. The SDK may send this target periodically as `motion_control_cmd (0x100)`.

`SendMotionCommandOnce()` is a low-level helper for tools/tests that need one explicit `motion_control_cmd (0x100)` frame.

SDK v0.1 should not provide high-level behavior such as automatic mode switching, automatic ACK waiting, ROS topic mapping, or emergency stop decisions. Those belong to the upper driver/application layer.

## Connection Handshake

`Connect()` should not report success after only opening the CAN transport.

Connection is considered successful only when:

- CAN interface is configured/opened successfully.
- SDK receives and parses one valid `system_version_feedback (0x205)` frame.
- `system_version_feedback.protocol_version` matches `CanConfig::expected_protocol_version`,
  default `0x0A`.

The SDK stores the decoded `system_version_feedback (0x205)` information once:

```cpp
struct VersionInfo {
  std::array<uint8_t, 5> uuid{};
  uint8_t system_software_hardware_version = 0;
  uint8_t chassis_type_version = 0;
  uint8_t protocol_version = 0;
};
```

No separate version feedback callback is required in v0.1. Upper layers can read the cached value with `GetVersionInfo()`.
The SDK also provides `IsMotionModeSwitchSupported()`, which returns true only when
`chassis_type_version` is `0x61`, `0x62`, or `0x63`.

If no valid matching `system_version_feedback (0x205)` arrives before `connect_timeout_ms`,
`connect()` returns false and records the failure in `HealthSnapshot`.

## `motion_control_cmd (0x100)` Command Timeout Protection

The SDK owns local timeout protection for the outgoing `motion_control_cmd (0x100)`.

Recommended behavior:

- SDK sends `motion_control_cmd (0x100)` periodically when connected and enabled, default period
  `20 ms`.
- Upper layer refreshes the target with `SetMotionCommand()`.
- SDK records `last_motion_command_update_time`.
- If no new motion command is set within the configured timeout, default `100 ms`, SDK sends zero
  velocity/zero steering in `motion_control_cmd (0x100)`.
- SDK exposes this state in `HealthSnapshot`, for example `motion_command_timeout_active`.
- SDK does not switch mode, clear faults, wait for ACK, reconnect CAN, or decide system-level emergency-stop behavior because of this timeout.

This is SDK-side command watchdog behavior. Firmware should still implement its own
`motion_control_cmd (0x100)` receive watchdog as the final hard protection.

## Timeout And Health Strategy

Except for the `motion_control_cmd (0x100)` watchdog above, SDK v0.1 does not perform
business-level timeout handling. It records receive timestamps, frame frequency, and health
metadata for upper layers.

Recommended SDK responsibilities:

- Record `last_rx_time` for every supported feedback CAN ID.
- Record measured frequency for every supported feedback CAN ID.
- Record parse/drop counters per CAN ID.
- Record transport errors from CAN read/write.
- Provide `GetFrameAge(can_id)` or equivalent.
- Provide `IsFrameFresh(can_id, timeout_ms)` helper.
- Provide a passive `HealthSnapshot`.

Recommended default freshness thresholds:

| Protocol frame | Meaning | Suggested stale threshold |
|---:|---|---:|
| `motion_control_feedback (0x200)` | Motion feedback | 100 ms |
| `system_info_feedback (0x204)` | System status/fault | 250 ms |
| `system_version_feedback (0x205)` | Version info | 250 ms |
| `bms_basic_feedback (0x206)`, `bms_fault_feedback (0x207)` | BMS feedback | 2500 ms |
| `motion_mode_feedback (0x220)` | Motion mode feedback, supported chassis only | 250 ms |
| `power_wheel_feedback (0x251-0x258)` | Power wheel feedback | 100 ms |
| `power_wheel_driver_feedback (0x261-0x268)` | Power wheel driver feedback | 500 ms |
| `servo_feedback (0x271-0x278)` | Servo feedback | 100 ms |
| `servo_driver_feedback (0x281-0x288)` | Servo driver feedback | 500 ms |
| `imu_feedback (0x300)` | IMU attitude and temperature feedback | 100 ms |
| `rc_feedback (0x301)` | RC online state and raw channel feedback | 250 ms |

Recommended upper-layer responsibilities:

- Decide whether the chassis is online/offline.
- Decide whether to publish diagnostics or warnings.
- Decide whether to stop the robot when feedback becomes stale.
- Decide whether to wait for mode/fault/calibration confirmation.

Recommended firmware responsibility:

- Treat `motion_control_cmd (0x100)` as a watchdog input.
- If no valid `motion_control_cmd (0x100)` frame is received for about 100 ms, set target velocity
  to zero.

## Transport Recovery

CAN transport recovery is transport-level, not protocol ACK handling.

SDK v0.1 behavior:

- Provide connection/configuration APIs for the CAN interface.
- Detect read/write failures and expose them in `HealthSnapshot`.
- Expose connection-attempt and transport-error counters in `HealthSnapshot`.
- Do not actively reconnect or recover the CAN interface.
- Do not hide repeated transport failures from the upper layer.
- A later upper-layer reconnect attempt should call `Disconnect()` then `Connect()` again; SDK
  should repeat the `system_version_feedback (0x205)` version check.

Reconnect/recovery is handled by the upper-layer software or system service.

Recommended system setup:

```bash
sudo ip link set can0 down
sudo ip link set can0 type can bitrate 500000 restart-ms 100
sudo ip link set can0 up
```

`restart-ms` lets the Linux CAN controller recover from bus-off automatically.

## Receive Notification

The SDK should provide optional receive callbacks to wake the upper layer when decoded data arrives.

Recommended callbacks:

```cpp
using MotionFeedbackCallback = std::function<void(const MotionFeedback&)>;
using SystemFeedbackCallback = std::function<void(const SystemFeedback&)>;
using ImuFeedbackCallback = std::function<void(const ImuFeedback&)>;
using RcFeedbackCallback = std::function<void(const RcFeedback&)>;
using HealthCallback = std::function<void(const HealthSnapshot&)>;

void SetMotionFeedbackCallback(MotionFeedbackCallback callback);
void SetSystemFeedbackCallback(SystemFeedbackCallback callback);
void SetImuFeedbackCallback(ImuFeedbackCallback callback);
void SetRcFeedbackCallback(RcFeedbackCallback callback);
void SetHealthCallback(HealthCallback callback);
```

Callback support is recommended, but polling getters must still be available. This keeps the SDK usable by both event-driven upper layers and simple polling applications.

Callback rules:

- Callbacks receive decoded data, not raw binary payloads.
- Callbacks should be invoked from the SDK receive dispatch context after parsing succeeds.
- Callback handlers must be lightweight and must not block the SDK receive loop.
- SDK should still update internal cached state before invoking callbacks.
- SDK should not require upper layers to use callbacks.
- Raw-frame callback is for diagnostics and protocol bring-up only; decoded frames should keep using
  typed callbacks.

This is an application-level notification mechanism, not a hardware interrupt.

## Reserved Feedback Extension

SDK v0.1 should keep a clear place for future feedback protocols that are not defined yet.

Recommended direction:

- Keep internal dispatch table keyed by CAN ID or CAN ID range.
- Add future decoders by registering a typed parser for a CAN ID/range.
- Do not expose reserved bytes from existing frames as meaningful fields.
- Do not publish undefined feedback as normal decoded chassis state.
- Expose undefined or parser-failed frames through a raw-frame callback for diagnostics.

Raw-frame diagnostics should stay separate from the normal SDK data API.

## Raw Frame Test Interface

SDK v0.1 provides `SendRawFrame()` for test tools and protocol bring-up.

Rules:

- Only standard 11-bit CAN IDs are accepted.
- DLC must fit classic CAN: 0-8.
- The API does not perform typed command validation or ACK waiting.
- Normal application control should use typed command APIs.

## Current Non-Goals

- No SDK-side ACK wait.
- No application CRC.
- No rolling counter.
- No generated fault text.
- No physical wheel/servo position mapping.
- No per-motor or per-servo duplicated parser classes for range frames.
- No decoded fields for undefined/reserved protocols.
- No ROS dependency.
- No binary `.so` packaging.
- No automatic CAN reconnect/recovery.
- No automatic safety action beyond `motion_control_cmd (0x100)` command timeout zeroing.
