/*
 * Copyright (C) 2026, MASC.
 * @Description: SDK to ROS message conversion helpers.
 */
#include "masc_chassis_ros_driver/ros_conversions.hpp"

#include <cmath>
#include <cstddef>
#include <cstdint>

namespace masc_chassis_ros_driver {
namespace {

constexpr double kPi = 3.14159265358979323846;

bool HasBit(std::uint32_t value, std::uint8_t bit) {
    return (value & (1u << bit)) != 0u;
}

void FillQuaternionFromRollPitchYaw(double roll, double pitch, double yaw, rosmsg::Imu *msg) {
    const double cr = std::cos(roll * 0.5);
    const double sr = std::sin(roll * 0.5);
    const double cp = std::cos(pitch * 0.5);
    const double sp = std::sin(pitch * 0.5);
    const double cy = std::cos(yaw * 0.5);
    const double sy = std::sin(yaw * 0.5);

    msg->orientation.w = cr * cp * cy + sr * sp * sy;
    msg->orientation.x = sr * cp * cy - cr * sp * sy;
    msg->orientation.y = cr * sp * cy + sr * cp * sy;
    msg->orientation.z = cr * cp * sy - sr * sp * cy;
}

}  // namespace

rosmsg::Header MakeHeader(const RosTime &stamp, const std::string &frame_id) {
    rosmsg::Header header;
    header.stamp = stamp;
    header.frame_id = frame_id;
    return header;
}

std::optional<masc_chassis_can_sdk::MotionMode> ToSdkMotionMode(std::uint8_t mode) {
    using MotionMode = masc_chassis_can_sdk::MotionMode;
    switch (mode) {
        case rosmsg::ChassisStatus::MOTION_MODE_DEFAULT_CHASSIS:
            return MotionMode::DefaultChassis;
        case rosmsg::ChassisStatus::MOTION_MODE_PARK:
            return MotionMode::Park;
        case rosmsg::ChassisStatus::MOTION_MODE_ACKERMANN:
            return MotionMode::Ackermann;
        case rosmsg::ChassisStatus::MOTION_MODE_SPIN:
            return MotionMode::Spin;
        case rosmsg::ChassisStatus::MOTION_MODE_LATERAL:
            return MotionMode::Lateral;
        case rosmsg::ChassisStatus::MOTION_MODE_DIAGONAL:
            return MotionMode::Diagonal;
        default:
            return std::nullopt;
    }
}

std::uint8_t ToRosMotionMode(masc_chassis_can_sdk::MotionMode mode) {
    switch (mode) {
        case masc_chassis_can_sdk::MotionMode::DefaultChassis:
            return rosmsg::ChassisStatus::MOTION_MODE_DEFAULT_CHASSIS;
        case masc_chassis_can_sdk::MotionMode::Park:
            return rosmsg::ChassisStatus::MOTION_MODE_PARK;
        case masc_chassis_can_sdk::MotionMode::Ackermann:
            return rosmsg::ChassisStatus::MOTION_MODE_ACKERMANN;
        case masc_chassis_can_sdk::MotionMode::Spin:
            return rosmsg::ChassisStatus::MOTION_MODE_SPIN;
        case masc_chassis_can_sdk::MotionMode::Lateral:
            return rosmsg::ChassisStatus::MOTION_MODE_LATERAL;
        case masc_chassis_can_sdk::MotionMode::Diagonal:
            return rosmsg::ChassisStatus::MOTION_MODE_DIAGONAL;
    }
    return rosmsg::ChassisStatus::MOTION_MODE_DEFAULT_CHASSIS;
}

std::uint8_t ToRosServoCalibrationState(masc_chassis_can_sdk::ServoCalibrationState state) {
    switch (state) {
        case masc_chassis_can_sdk::ServoCalibrationState::NotCalibrated:
            return rosmsg::ServoMotor::SERVO_CALIBRATION_NOT_CALIBRATED;
        case masc_chassis_can_sdk::ServoCalibrationState::Calibrating:
            return rosmsg::ServoMotor::SERVO_CALIBRATION_CALIBRATING;
        case masc_chassis_can_sdk::ServoCalibrationState::Calibrated:
            return rosmsg::ServoMotor::SERVO_CALIBRATION_CALIBRATED;
    }
    return rosmsg::ServoMotor::SERVO_CALIBRATION_NOT_CALIBRATED;
}

std::uint8_t ToChassisState(std::uint32_t raw_status) {
    if (HasBit(raw_status, 0)) return rosmsg::ChassisStatus::CHASSIS_STATE_ESTOP;
    if (HasBit(raw_status, 1)) return rosmsg::ChassisStatus::CHASSIS_STATE_FAULT;
    if (HasBit(raw_status, 7)) return rosmsg::ChassisStatus::CHASSIS_STATE_OBSTACLE;
    if (HasBit(raw_status, 2)) return rosmsg::ChassisStatus::CHASSIS_STATE_LOW_BATTERY;
    if (HasBit(raw_status, 5)) return rosmsg::ChassisStatus::CHASSIS_STATE_REMOTE_CONTROL;
    if (HasBit(raw_status, 6)) return rosmsg::ChassisStatus::CHASSIS_STATE_COMM_CONTROL;
    if (HasBit(raw_status, 4)) return rosmsg::ChassisStatus::CHASSIS_STATE_READY;
    if (HasBit(raw_status, 3)) return rosmsg::ChassisStatus::CHASSIS_STATE_CHARGING;
    return rosmsg::ChassisStatus::CHASSIS_STATE_UNKNOWN;
}

bool IsChargingStationDocked(std::uint32_t raw_status) {
    return HasBit(raw_status, 3);
}

rosmsg::ChassisStatus BuildChassisStatus(
    const RosTime &stamp, const std::optional<masc_chassis_can_sdk::SystemFeedback> &system,
    const std::optional<masc_chassis_can_sdk::MotionModeFeedback> &mode) {
    rosmsg::ChassisStatus msg;
    msg.header = MakeHeader(stamp);
    msg.chassis_state = rosmsg::ChassisStatus::CHASSIS_STATE_UNKNOWN;
    msg.current_motion_mode = rosmsg::ChassisStatus::MOTION_MODE_DEFAULT_CHASSIS;

    if (system.has_value()) {
        msg.raw_chassis_state = system->m_system_status;
        msg.chassis_fault = system->m_system_fault;
        msg.charging_station_docked = IsChargingStationDocked(system->m_system_status);
        msg.chassis_state = ToChassisState(system->m_system_status);
    }
    if (mode.has_value()) {
        msg.current_motion_mode = ToRosMotionMode(mode->m_current_motion_mode);
        msg.motion_mode_switching = mode->m_motion_mode_switching;
    }
    return msg;
}

rosmsg::BmsStatus BuildBmsStatus(
    const RosTime &stamp, bool timed_out,
    const std::optional<masc_chassis_can_sdk::BmsBasicFeedback> &basic,
    const std::optional<masc_chassis_can_sdk::BmsFaultFeedback> &fault) {
    rosmsg::BmsStatus msg;
    msg.header = MakeHeader(stamp);
    if (basic.has_value()) {
        msg.bat_soc = basic->m_battery_soc_percent;
        msg.bat_soh = basic->m_battery_soh_percent;
        msg.bat_voltage = basic->m_battery_voltage_v;
        msg.bat_current = basic->m_battery_current_a;
        msg.bat_max_voltage = basic->m_battery_full_voltage_v;
    }
    if (fault.has_value()) {
        msg.bat_temp_max = fault->m_battery_temp_max_deg_c;
        msg.bat_temp_min = fault->m_battery_temp_min_deg_c;
    }

    if (timed_out) {
        msg.bms_health = rosmsg::BmsStatus::BMS_HEALTH_TIMEOUT;
    } else if (fault.has_value() && fault->m_battery_fault != 0u) {
        msg.bms_health = rosmsg::BmsStatus::BMS_HEALTH_UNSPEC_FAILURE;
    } else if (basic.has_value()) {
        msg.bms_health = rosmsg::BmsStatus::BMS_HEALTH_GOOD;
    } else {
        msg.bms_health = rosmsg::BmsStatus::BMS_HEALTH_UNKNOWN;
    }
    return msg;
}

rosmsg::DriveMotor BuildDriveMotor(const RosTime &stamp,
                                   const masc_chassis_can_sdk::PowerWheelFeedback &feedback) {
    rosmsg::DriveMotor msg;
    msg.header = MakeHeader(stamp);
    msg.index = static_cast<std::uint8_t>(feedback.m_index);
    msg.speed = feedback.m_wheel_speed_mps;
    msg.current = feedback.m_wheel_current_a;
    msg.position = feedback.m_wheel_position_m;
    return msg;
}

rosmsg::DriveMotorStatus BuildDriveMotorStatus(
    const RosTime &stamp, const masc_chassis_can_sdk::PowerWheelDriverFeedback &feedback) {
    rosmsg::DriveMotorStatus msg;
    msg.header = MakeHeader(stamp);
    msg.index = static_cast<std::uint8_t>(feedback.m_index);
    msg.motor_temperature = feedback.m_motor_temperature_deg_c;
    msg.driver_temperature = feedback.m_driver_temperature_deg_c;
    msg.driver_fault = feedback.m_driver_fault;
    return msg;
}

rosmsg::ServoMotor BuildServoMotor(const RosTime &stamp,
                                   const masc_chassis_can_sdk::ServoFeedback &feedback) {
    rosmsg::ServoMotor msg;
    msg.header = MakeHeader(stamp);
    msg.index = static_cast<std::uint8_t>(feedback.m_index);
    msg.calibration_state = ToRosServoCalibrationState(feedback.m_calibration_state);
    msg.angle = feedback.m_servo_angle_deg * kPi / 180.0;
    msg.current = feedback.m_servo_current_a;
    return msg;
}

rosmsg::ServoMotorStatus BuildServoMotorStatus(
    const RosTime &stamp, const masc_chassis_can_sdk::ServoDriverFeedback &feedback) {
    rosmsg::ServoMotorStatus msg;
    msg.header = MakeHeader(stamp);
    msg.index = static_cast<std::uint8_t>(feedback.m_index);
    msg.motor_temperature = feedback.m_motor_temperature_deg_c;
    msg.driver_temperature = feedback.m_driver_temperature_deg_c;
    msg.driver_fault = feedback.m_driver_fault;
    return msg;
}

rosmsg::Imu BuildImu(const RosTime &stamp, const std::string &frame_id,
                     const masc_chassis_can_sdk::ImuFeedback &feedback) {
    rosmsg::Imu msg;
    msg.header = MakeHeader(stamp, frame_id);
    FillQuaternionFromRollPitchYaw(feedback.m_roll_rad, feedback.m_pitch_rad, feedback.m_yaw_rad,
                                   &msg);
    msg.angular_velocity_covariance[0] = -1.0;
    msg.linear_acceleration_covariance[0] = -1.0;
    return msg;
}

rosmsg::RcStatus BuildRcStatus(const RosTime &stamp,
                               const masc_chassis_can_sdk::RcFeedback &feedback) {
    rosmsg::RcStatus msg;
    msg.header = MakeHeader(stamp);
    msg.online = feedback.m_online;
    for (std::size_t i = 0; i < feedback.m_channels.size(); ++i) {
        msg.channels[i] = feedback.m_channels[i];
    }
    return msg;
}

}  // namespace masc_chassis_ros_driver
