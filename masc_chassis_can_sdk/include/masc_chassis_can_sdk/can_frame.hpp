/*
 * Copyright (C) 2026, MASC Robotics, INC.
 * @Version: V1.0
 * @Author: owen (keaa@keaa.net)
 * @Date: 2026-05-03 21:37:05
 * @LastEditTime: 2026-05-03 21:51:26
 * @LastEditors: owen (keaa@keaa.net)
 * @Description: Fixed-size classic CAN frame model used by MASC Chassis CAN SDK.
 */
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

namespace masc_chassis_can_sdk {

/// MASC CAN V10 uses a fixed 8-byte classic CAN payload.
constexpr std::size_t kCanPayloadSize = 8;
/// Expected DLC for all MASC CAN V10 frames.
constexpr std::uint8_t kCanDlc = 8;
/// Maximum 11-bit standard CAN identifier.
constexpr std::uint16_t kMaxStandardCanId = 0x7FF;

/// Platform-neutral CAN frame used by the SDK.
///
/// This type intentionally avoids SocketCAN or vendor-specific fields so the protocol and runtime
/// layers can stay portable.
struct CanFrame {
    /// 11-bit standard CAN identifier.
    std::uint16_t m_id = 0;
    /// Data length code. MASC V10 expects this to be 8.
    std::uint8_t m_dlc = kCanDlc;
    /// Payload bytes. Reserved bytes should be zero when sending and ignored when receiving.
    std::array<std::uint8_t, kCanPayloadSize> m_data{};
};

/// Returns true when the CAN ID fits in an 11-bit standard identifier.
inline bool IsStandardCanId(std::uint16_t can_id) {
    return can_id <= kMaxStandardCanId;
}

/// Returns true when the frame has the fixed V10 DLC.
inline bool HasValidV10Dlc(const CanFrame &frame) {
    return frame.m_dlc == kCanDlc;
}

}  // namespace masc_chassis_can_sdk
