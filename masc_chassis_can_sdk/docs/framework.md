# MASC Chassis CAN SDK Framework

MASC is the English company name of 多机协同（苏州）有限公司.

## Current Layers

SDK v0.1 is split into four layers:

| Layer | Responsibility | Current files |
|---|---|---|
| CAN frame model | Minimal 11-bit CAN frame container with up to 8 Byte payload | `include/masc_chassis_can_sdk/can_frame.hpp` |
| Data model | Decoded protocol structs and health structs | `include/masc_chassis_can_sdk/types.hpp` |
| Chassis protocol codec | Little-Endian pack/unpack for each V10 CAN ID | `include/masc_chassis_can_sdk/chassis_protocol.hpp`, `src/chassis_protocol.cpp` |
| Runtime SDK | SocketCAN, receive loop, cache, callbacks, `motion_control_cmd (0x100)` watchdog | `include/masc_chassis_can_sdk/chassis_sdk.hpp`, `src/chassis_sdk.cpp` |

The current implementation builds these layers around a platform-neutral transport interface.

## Data Flow

```text
SocketCAN can_frame
  -> CanFrame
  -> chassis_protocol::ParseXxx()
  -> decoded feedback struct
  -> SDK state cache
  -> callback and/or polling getter
```

Outgoing control path:

```text
MotionCommand / MotionMode / fault_id / servo_id
  -> chassis_protocol::PackXxx()
  -> CanFrame
  -> SocketCAN write
```

Raw diagnostic path:

```text
Unsupported or parser-failed CanFrame
  -> RawFrameCallback

CanFrame from test tool
  -> SendRawFrame()
  -> SocketCAN write
```

## Decoded Structures

The SDK public API should expose decoded domain structures:

| Protocol frame | Decoded structure |
|---|---|
| `motion_control_cmd (0x100)` | `MotionCommand` for outgoing pack |
| `motion_control_feedback (0x200)` | `MotionFeedback` |
| `system_info_feedback (0x204)` | `SystemFeedback` |
| `system_version_feedback (0x205)` | `VersionInfo` |
| `bms_basic_feedback (0x206)` | `BmsBasicFeedback` |
| `bms_fault_feedback (0x207)` | `BmsFaultFeedback` |
| `motion_mode_feedback (0x220)` | `MotionModeFeedback` |
| `power_wheel_feedback (0x251-0x258)` | `PowerWheelFeedback` |
| `power_wheel_driver_feedback (0x261-0x268)` | `PowerWheelDriverFeedback` |
| `servo_feedback (0x271-0x278)` | `ServoFeedback` |
| `servo_driver_feedback (0x281-0x288)` | `ServoDriverFeedback` |
| `imu_feedback (0x300)` | `ImuFeedback` |
| `rc_feedback (0x301)` | `RcFeedback` |

No public business API should require upper layers to decode raw bytes.

## Range Frame Rule

Range frames share one parser per frame family. The CAN ID only maps to an index:

| Protocol frame | Index |
|---|---|
| `power_wheel_feedback (0x251-0x258)` | `can_id - 0x251` |
| `power_wheel_driver_feedback (0x261-0x268)` | `can_id - 0x261` |
| `servo_feedback (0x271-0x278)` | `can_id - 0x271` |
| `servo_driver_feedback (0x281-0x288)` | `can_id - 0x281` |

Missing indexes are normal. For example, a four-motor chassis may only publish
`power_wheel_feedback (0x251-0x254)`.

## Runtime Cache Plan

The runtime SDK should maintain:

- Latest decoded singleton feedback: motion, system, version, BMS, mode.
- Indexed feedback arrays for wheel/servo families, each slot as `std::optional<T>`.
- `FrameStats` keyed by CAN ID.
- One `HealthSnapshot`.

Cache shape:

```cpp
struct ChassisStateCache {
    std::optional<MotionFeedback> m_motion_feedback;
    std::optional<SystemFeedback> m_system_feedback;
    std::optional<VersionInfo> m_version_info;
    std::optional<BmsBasicFeedback> m_bms_basic_feedback;
    std::optional<BmsFaultFeedback> m_bms_fault_feedback;
    std::optional<MotionModeFeedback> m_motion_mode_feedback;
    std::optional<ImuFeedback> m_imu_feedback;
    std::optional<RcFeedback> m_rc_feedback;

    std::array<std::optional<PowerWheelFeedback>, kMaxIndexedDevices> m_power_wheels;
    std::array<std::optional<PowerWheelDriverFeedback>, kMaxIndexedDevices> m_power_wheel_drivers;
    std::array<std::optional<ServoFeedback>, kMaxIndexedDevices> m_servos;
    std::array<std::optional<ServoDriverFeedback>, kMaxIndexedDevices> m_servo_drivers;

    std::unordered_map<std::uint16_t, FrameStats> m_frame_stats;
    HealthSnapshot m_health;
};
```

## Dispatch Plan

The receive loop should dispatch by CAN ID:

```text
motion_control_feedback (0x200) -> ParseMotionFeedback
system_info_feedback (0x204) -> ParseSystemFeedback
system_version_feedback (0x205) -> ParseVersionInfo
bms_basic_feedback (0x206) -> ParseBmsBasicFeedback
bms_fault_feedback (0x207) -> ParseBmsFaultFeedback
motion_mode_feedback (0x220) -> ParseMotionModeFeedback
power_wheel_feedback (0x251-0x258) -> ParsePowerWheelFeedback
power_wheel_driver_feedback (0x261-0x268) -> ParsePowerWheelDriverFeedback
servo_feedback (0x271-0x278) -> ParseServoFeedback
servo_driver_feedback (0x281-0x288) -> ParseServoDriverFeedback
imu_feedback (0x300) -> ParseImuFeedback
rc_feedback (0x301) -> ParseRcFeedback
```

After a parse succeeds:

1. Update the corresponding cache entry.
2. Update `FrameStats`.
3. Update `HealthSnapshot` if needed.
4. Invoke optional callback for that decoded data type.

After a parse fails:

1. Increment parse/drop counters.
2. Do not update cached feedback.
3. Invoke optional raw-frame callback.
4. Optionally notify health callback.

## Connection Plan

`Connect()` should:

1. Open/configure the CAN interface.
2. Start receiving frames.
3. Wait for a valid `system_version_feedback (0x205)`.
4. Compare `VersionInfo::m_protocol_version` with `CanConfig::m_expected_protocol_version`.
5. Return success only when the version matches.

The cached `VersionInfo` is enough for v0.1; no separate version callback is required.

## `motion_control_cmd (0x100)` Watchdog Plan

The runtime SDK should own the outgoing command watchdog:

- `SetMotionCommand()` updates the target and timestamp.
- A periodic sender writes `motion_control_cmd (0x100)` every 20 ms by default.
- If target update age exceeds 100 ms by default, sender packs and sends a zero `MotionCommand`.
- The SDK reports this via `HealthSnapshot::m_motion_command_timeout_active`.

This watchdog does not replace firmware-side timeout protection.
