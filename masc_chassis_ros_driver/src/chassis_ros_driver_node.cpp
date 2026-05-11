/*
 * Copyright (C) 2026, MASC.
 * @Description: ROS1/ROS2 node for the MASC chassis CAN SDK.
 */
#include "masc_chassis_ros_driver/chassis_ros_driver_node.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <iomanip>
#include <sstream>
#include <string>
#include <utility>

#include "masc_chassis_can_sdk/chassis_protocol.hpp"

namespace masc_chassis_ros_driver {
namespace {

std::uint8_t ToRosCommState(ConnectionState state) {
    switch (state) {
        case ConnectionState::Disconnected:
            return rosmsg::CommStatus::COMM_STATE_DISCONNECTED;
        case ConnectionState::Connecting:
            return rosmsg::CommStatus::COMM_STATE_CONNECTING;
        case ConnectionState::ProtocolMismatch:
            return rosmsg::CommStatus::COMM_STATE_PROTOCOL_MISMATCH;
        case ConnectionState::Connected:
            return rosmsg::CommStatus::COMM_STATE_CONNECTED;
        case ConnectionState::Unknown:
        default:
            return rosmsg::CommStatus::COMM_STATE_UNKNOWN;
    }
}

std::uint8_t ToRosFailReason(FailReason reason) {
    switch (reason) {
        case FailReason::None:
            return rosmsg::CommStatus::FAIL_REASON_NONE;
        case FailReason::PortOpenFailed:
            return rosmsg::CommStatus::FAIL_REASON_PORT_OPEN_FAILED;
        case FailReason::VersionTimeout:
            return rosmsg::CommStatus::FAIL_REASON_VERSION_TIMEOUT;
        case FailReason::ProtocolVersionMismatch:
            return rosmsg::CommStatus::FAIL_REASON_PROTOCOL_VERSION_MISMATCH;
        case FailReason::ReadError:
            return rosmsg::CommStatus::FAIL_REASON_READ_ERROR;
        case FailReason::WriteError:
            return rosmsg::CommStatus::FAIL_REASON_WRITE_ERROR;
        case FailReason::TransportError:
            return rosmsg::CommStatus::FAIL_REASON_TRANSPORT_ERROR;
        case FailReason::Unknown:
        default:
            return rosmsg::CommStatus::FAIL_REASON_UNKNOWN;
    }
}

template <typename CacheT>
void UpdateLatestStamp(const CacheT &cache, RosTime *latest_stamp, bool *has_stamp) {
    if (!cache.m_valid) {
        return;
    }
    if (!*has_stamp || SecondsBetween(*latest_stamp, cache.m_stamp) > 0.0) {
        *latest_stamp = cache.m_stamp;
        *has_stamp = true;
    }
}

std::string FormatCanId(std::uint16_t can_id) {
    std::ostringstream stream;
    stream << "0x" << std::uppercase << std::hex << can_id;
    return stream.str();
}

}  // namespace

#if defined(MASC_CHASSIS_USE_ROS2)
ChassisRosDriverNode::ChassisRosDriverNode(const rclcpp::NodeOptions &options)
    : RosNodeBase("masc_chassis", options) {
    Initialize();
}
#else
ChassisRosDriverNode::ChassisRosDriverNode() : RosNodeBase("masc_chassis") {
    Initialize();
}
#endif

ChassisRosDriverNode::~ChassisRosDriverNode() {
    m_stop_requested = true;
    m_sdk.Disconnect();
    if (m_connect_thread.joinable()) {
        m_connect_thread.join();
    }
}

void ChassisRosDriverNode::Initialize() {
    LoadParameters();
    m_command_filter.Configure(m_command_filter_config);
    m_odom_integrator.Configure(m_odom_config);
    m_tracked_can_ids = BuildTrackedCanIds();
    SetupRosInterfaces();
    SetupSdkCallbacks();
    StartConnectThread();
    MCHASSIS_INFO(this, "MASC chassis ROS driver started");
}

void ChassisRosDriverNode::LoadParameters() {
    m_can_config.m_interface_name =
        DeclareParameter(this, "can.interface_name", std::string("can0"));
    m_can_config.m_bitrate = DeclareParameter(this, "can.bitrate", 500000);
    m_can_config.m_expected_protocol_version = static_cast<std::uint8_t>(
        DeclareParameter(this, "can.expected_protocol_version", 10));
    m_can_config.m_connect_timeout_ms = DeclareParameter(this, "can.connect_timeout_ms", 1000);
    m_auto_reconnect = DeclareParameter(this, "can.auto_reconnect", true);
    m_reconnect_period_ms = DeclareParameter(this, "can.reconnect_period_ms", 1000);

    m_can_config.m_motion_command_period_ms = DeclareParameter(this, "command.period_ms", 20);
    m_can_config.m_motion_command_timeout_ms = DeclareParameter(this, "command.timeout_ms", 100);
    m_stamped_control = DeclareParameter(this, "command.stamped_control", false);
    m_command_filter_config.m_timeout_ms = m_can_config.m_motion_command_timeout_ms;
    m_command_filter_config.m_max_linear_x =
        DeclareParameter(this, "command.max_linear_x", 0.3);
    m_command_filter_config.m_max_linear_y =
        DeclareParameter(this, "command.max_linear_y", 0.3);
    m_command_filter_config.m_max_angular_z =
        DeclareParameter(this, "command.max_angular_z", 0.35);
    m_command_filter_config.m_max_steering_angle =
        DeclareParameter(this, "command.max_steering_angle", 0.6);

    m_odom_config.m_odom_frame_id =
        DeclareParameter(this, "odom.frame_id", std::string("odom"));
    m_odom_config.m_base_frame_id =
        DeclareParameter(this, "odom.child_frame_id", std::string("base_link"));
    m_publish_tf = DeclareParameter(this, "odom.publish_tf", false);
    m_odom_config.m_linear_scale = DeclareParameter(this, "odom.linear_scale", 1.0);
    m_odom_config.m_angular_scale = DeclareParameter(this, "odom.angular_scale", 1.0);

    m_odom_hz = DeclareParameter(this, "publish_rate.odom_hz", 100.0);
    m_chassis_status_hz = DeclareParameter(this, "publish_rate.chassis_status_hz", 10.0);
    m_motor_hz = DeclareParameter(this, "publish_rate.motor_hz", 50.0);
    m_motor_status_hz = DeclareParameter(this, "publish_rate.motor_status_hz", 10.0);
    m_bms_hz = DeclareParameter(this, "publish_rate.bms_hz", 1.0);
    m_comm_hz = DeclareParameter(this, "publish_rate.comm_hz", 1.0);
    m_frame_stats_hz = DeclareParameter(this, "publish_rate.frame_stats_hz", 1.0);

    m_motion_feedback_timeout_ms =
        DeclareParameter(this, "freshness.motion_feedback_timeout_ms", 200);
    m_system_feedback_timeout_ms =
        DeclareParameter(this, "freshness.system_feedback_timeout_ms", 500);
    m_bms_feedback_timeout_ms = DeclareParameter(this, "freshness.bms_feedback_timeout_ms", 2500);
}

void ChassisRosDriverNode::SetupRosInterfaces() {
    m_odom_publisher = CreatePublisher<rosmsg::Odometry>(this, "~/odom", 10);
    m_chassis_status_publisher =
        CreatePublisher<rosmsg::ChassisStatus>(this, "~/chassis_status", 10);
    m_bms_status_publisher = CreatePublisher<rosmsg::BmsStatus>(this, "~/bms_status", 10);
    m_comm_status_publisher = CreatePublisher<rosmsg::CommStatus>(this, "~/comm_status", 10);
    m_drive_motors_publisher =
        CreatePublisher<rosmsg::DriveMotorArray>(this, "~/drive_motors", 10);
    m_drive_motor_status_publisher =
        CreatePublisher<rosmsg::DriveMotorStatusArray>(this, "~/drive_motor_status", 10);
    m_servo_motors_publisher =
        CreatePublisher<rosmsg::ServoMotorArray>(this, "~/servo_motors", 10);
    m_servo_motor_status_publisher =
        CreatePublisher<rosmsg::ServoMotorStatusArray>(this, "~/servo_motor_status", 10);
    m_can_frame_stats_publisher =
        CreatePublisher<rosmsg::CanFrameStatsArray>(this, "~/can_frame_stats", 5);

    if (m_stamped_control) {
        m_cmd_vel_stamped_subscription = CreateSubscription<rosmsg::TwistStamped>(
            this, "~/cmd_vel", 10,
            [this](const rosmsg::TwistStamped &msg) { CmdVelStampedCallback(msg); });
    } else {
        m_cmd_vel_subscription = CreateSubscription<rosmsg::Twist>(
            this, "~/cmd_vel", 10, [this](const rosmsg::Twist &msg) { CmdVelCallback(msg); });
    }

    m_set_motion_mode_service = CreateService<rosmsg::SetMotionMode>(
        this, "~/set_motion_mode",
        [this](const rosmsg::SetMotionMode::Request &request,
               rosmsg::SetMotionMode::Response &response) {
            HandleSetMotionMode(request, response);
        });
    m_clear_fault_service = CreateService<rosmsg::ClearFault>(
        this, "~/clear_fault",
        [this](const rosmsg::ClearFault::Request &request,
               rosmsg::ClearFault::Response &response) { HandleClearFault(request, response); });
    m_calibrate_servo_service = CreateService<rosmsg::CalibrateServo>(
        this, "~/calibrate_servo",
        [this](const rosmsg::CalibrateServo::Request &request,
               rosmsg::CalibrateServo::Response &response) {
            HandleCalibrateServo(request, response);
        });

    m_command_timer = CreateTimer(this, std::chrono::milliseconds(m_can_config.m_motion_command_period_ms),
                                  [this]() { CommandTimerCallback(); });
    m_odom_timer = CreateTimer(this, PeriodFromHz(m_odom_hz), [this]() { PublishOdom(); });
    m_chassis_status_timer = CreateTimer(this, PeriodFromHz(m_chassis_status_hz),
                                         [this]() { PublishChassisStatus(); });
    m_bms_timer = CreateTimer(this, PeriodFromHz(m_bms_hz), [this]() { PublishBmsStatus(); });
    m_comm_timer = CreateTimer(this, PeriodFromHz(m_comm_hz), [this]() { PublishCommStatus(); });
    m_motor_timer = CreateTimer(this, PeriodFromHz(m_motor_hz), [this]() {
        PublishDriveMotors();
        PublishServoMotors();
    });
    m_motor_status_timer = CreateTimer(this, PeriodFromHz(m_motor_status_hz), [this]() {
        PublishDriveMotorStatus();
        PublishServoMotorStatus();
    });
    m_frame_stats_timer =
        CreateTimer(this, PeriodFromHz(m_frame_stats_hz), [this]() { PublishCanFrameStats(); });

    if (m_publish_tf) {
#if defined(MASC_CHASSIS_USE_ROS2)
        m_tf_broadcaster = std::make_shared<tf2_ros::TransformBroadcaster>(this);
#else
        m_tf_broadcaster = std::make_shared<tf2_ros::TransformBroadcaster>();
#endif
    }
}

void ChassisRosDriverNode::SetupSdkCallbacks() {
    m_sdk.SetMotionFeedbackCallback([this](const masc_chassis_can_sdk::MotionFeedback &feedback) {
        std::lock_guard<std::mutex> lock(m_cache_mutex);
        m_motion_feedback.m_data = feedback;
        m_motion_feedback.m_stamp = Now(this);
        m_motion_feedback.m_valid = true;
        m_motion_feedback.m_sequence++;
    });
    m_sdk.SetSystemFeedbackCallback([this](const masc_chassis_can_sdk::SystemFeedback &feedback) {
        std::lock_guard<std::mutex> lock(m_cache_mutex);
        m_system_feedback.m_data = feedback;
        m_system_feedback.m_stamp = Now(this);
        m_system_feedback.m_valid = true;
        m_system_feedback.m_sequence++;
    });
    m_sdk.SetMotionModeFeedbackCallback(
        [this](const masc_chassis_can_sdk::MotionModeFeedback &feedback) {
            std::lock_guard<std::mutex> lock(m_cache_mutex);
            m_motion_mode_feedback.m_data = feedback;
            m_motion_mode_feedback.m_stamp = Now(this);
            m_motion_mode_feedback.m_valid = true;
            m_motion_mode_feedback.m_sequence++;
        });
    m_sdk.SetBmsBasicFeedbackCallback(
        [this](const masc_chassis_can_sdk::BmsBasicFeedback &feedback) {
            std::lock_guard<std::mutex> lock(m_cache_mutex);
            m_bms_basic_feedback.m_data = feedback;
            m_bms_basic_feedback.m_stamp = Now(this);
            m_bms_basic_feedback.m_valid = true;
            m_bms_basic_feedback.m_sequence++;
        });
    m_sdk.SetBmsFaultFeedbackCallback(
        [this](const masc_chassis_can_sdk::BmsFaultFeedback &feedback) {
            std::lock_guard<std::mutex> lock(m_cache_mutex);
            m_bms_fault_feedback.m_data = feedback;
            m_bms_fault_feedback.m_stamp = Now(this);
            m_bms_fault_feedback.m_valid = true;
            m_bms_fault_feedback.m_sequence++;
        });
    m_sdk.SetPowerWheelFeedbackCallback(
        [this](const masc_chassis_can_sdk::PowerWheelFeedback &feedback) {
            if (feedback.m_index >= m_power_wheel_feedback.size()) return;
            std::lock_guard<std::mutex> lock(m_cache_mutex);
            auto &cache = m_power_wheel_feedback[feedback.m_index];
            cache.m_data = feedback;
            cache.m_stamp = Now(this);
            cache.m_valid = true;
            cache.m_sequence++;
            m_drive_motors_sequence++;
        });
    m_sdk.SetPowerWheelDriverFeedbackCallback(
        [this](const masc_chassis_can_sdk::PowerWheelDriverFeedback &feedback) {
            if (feedback.m_index >= m_power_wheel_driver_feedback.size()) return;
            std::lock_guard<std::mutex> lock(m_cache_mutex);
            auto &cache = m_power_wheel_driver_feedback[feedback.m_index];
            cache.m_data = feedback;
            cache.m_stamp = Now(this);
            cache.m_valid = true;
            cache.m_sequence++;
            m_drive_motor_status_sequence++;
        });
    m_sdk.SetServoFeedbackCallback([this](const masc_chassis_can_sdk::ServoFeedback &feedback) {
        if (feedback.m_index >= m_servo_feedback.size()) return;
        std::lock_guard<std::mutex> lock(m_cache_mutex);
        auto &cache = m_servo_feedback[feedback.m_index];
        cache.m_data = feedback;
        cache.m_stamp = Now(this);
        cache.m_valid = true;
        cache.m_sequence++;
        m_servo_motors_sequence++;
    });
    m_sdk.SetServoDriverFeedbackCallback(
        [this](const masc_chassis_can_sdk::ServoDriverFeedback &feedback) {
            if (feedback.m_index >= m_servo_driver_feedback.size()) return;
            std::lock_guard<std::mutex> lock(m_cache_mutex);
            auto &cache = m_servo_driver_feedback[feedback.m_index];
            cache.m_data = feedback;
            cache.m_stamp = Now(this);
            cache.m_valid = true;
            cache.m_sequence++;
            m_servo_motor_status_sequence++;
        });
}

void ChassisRosDriverNode::StartConnectThread() {
    m_stop_requested = false;
    m_connect_thread = std::thread(&ChassisRosDriverNode::ConnectLoop, this);
}

void ChassisRosDriverNode::ConnectLoop() {
    while (!m_stop_requested.load()) {
        SetConnectionState(ConnectionState::Connecting, FailReason::None);
        if (!m_sdk.Configure(m_can_config)) {
            m_sdk.Disconnect();
            m_sdk.Configure(m_can_config);
        }

        const bool connected = m_sdk.Connect();
        if (m_stop_requested.load()) {
            break;
        }

        if (connected) {
            SetConnectionState(ConnectionState::Connected, FailReason::None);
            MCHASSIS_INFO(this, "Connected to chassis CAN interface %s",
                          m_can_config.m_interface_name.c_str());
            while (!m_stop_requested.load() && m_sdk.IsConnected()) {
                SleepInterruptible(std::chrono::milliseconds(200));
            }
            SetConnectionState(ConnectionState::Disconnected, FailReason::TransportError);
        } else {
            const FailReason reason = DetermineConnectFailReason();
            const ConnectionState state = reason == FailReason::ProtocolVersionMismatch
                                              ? ConnectionState::ProtocolMismatch
                                              : ConnectionState::Disconnected;
            SetConnectionState(state, reason);
            MCHASSIS_WARN(this, "Failed to connect chassis CAN interface %s",
                          m_can_config.m_interface_name.c_str());
        }

        if (!m_auto_reconnect) {
            break;
        }
        SleepInterruptible(std::chrono::milliseconds(m_reconnect_period_ms));
    }
}

void ChassisRosDriverNode::SleepInterruptible(std::chrono::milliseconds duration) const {
    constexpr auto kStep = std::chrono::milliseconds(50);
    auto slept = std::chrono::milliseconds(0);
    while (!m_stop_requested.load() && slept < duration) {
        const auto remain = duration - slept;
        const auto step = remain < kStep ? remain : kStep;
        std::this_thread::sleep_for(step);
        slept += step;
    }
}

void ChassisRosDriverNode::CmdVelCallback(const rosmsg::Twist &msg) {
    std::lock_guard<std::mutex> lock(m_command_mutex);
    m_latest_cmd_vel = msg;
    m_last_cmd_vel_time = Now(this);
    m_has_cmd_vel = true;
}

void ChassisRosDriverNode::CmdVelStampedCallback(const rosmsg::TwistStamped &msg) {
    CmdVelCallback(msg.twist);
}

void ChassisRosDriverNode::CommandTimerCallback() {
    if (!m_sdk.IsConnected()) {
        return;
    }

    rosmsg::Twist twist;
    RosTime stamp;
    bool has_command = false;
    {
        std::lock_guard<std::mutex> lock(m_command_mutex);
        twist = m_latest_cmd_vel;
        stamp = m_last_cmd_vel_time;
        has_command = m_has_cmd_vel;
    }

    const auto command = m_command_filter.BuildCommand(twist, has_command, stamp, Now(this));
    m_sdk.SetMotionCommand(command);
}

void ChassisRosDriverNode::PublishOdom() {
    StampedCache<masc_chassis_can_sdk::MotionFeedback> motion;
    {
        std::lock_guard<std::mutex> lock(m_cache_mutex);
        motion = m_motion_feedback;
    }

    if (!motion.m_valid || IsCacheStale(motion, m_motion_feedback_timeout_ms)) {
        return;
    }
    if (motion.m_sequence == m_last_odom_sequence) {
        return;
    }

    m_last_odom = m_odom_integrator.Integrate(motion.m_data, motion.m_stamp);
    m_last_odom_sequence = motion.m_sequence;
    Publish(m_odom_publisher, m_last_odom);
    if (m_tf_broadcaster) {
        m_tf_broadcaster->sendTransform(m_odom_integrator.BuildTransform(m_last_odom));
    }
}

void ChassisRosDriverNode::PublishChassisStatus() {
    StampedCache<masc_chassis_can_sdk::SystemFeedback> system;
    StampedCache<masc_chassis_can_sdk::MotionModeFeedback> mode;
    {
        std::lock_guard<std::mutex> lock(m_cache_mutex);
        system = m_system_feedback;
        mode = m_motion_mode_feedback;
    }
    if (system.m_sequence == m_last_chassis_status_system_sequence &&
        mode.m_sequence == m_last_chassis_status_mode_sequence) {
        return;
    }

    std::optional<masc_chassis_can_sdk::SystemFeedback> system_value;
    std::optional<masc_chassis_can_sdk::MotionModeFeedback> mode_value;
    RosTime stamp = Now(this);
    if (system.m_valid && !IsCacheStale(system, m_system_feedback_timeout_ms)) {
        system_value = system.m_data;
        stamp = system.m_stamp;
    }
    if (mode.m_valid && !IsCacheStale(mode, m_system_feedback_timeout_ms)) {
        mode_value = mode.m_data;
    }
    Publish(m_chassis_status_publisher, BuildChassisStatus(stamp, system_value, mode_value));
    m_last_chassis_status_system_sequence = system.m_sequence;
    m_last_chassis_status_mode_sequence = mode.m_sequence;
}

void ChassisRosDriverNode::PublishBmsStatus() {
    StampedCache<masc_chassis_can_sdk::BmsBasicFeedback> basic;
    StampedCache<masc_chassis_can_sdk::BmsFaultFeedback> fault;
    {
        std::lock_guard<std::mutex> lock(m_cache_mutex);
        basic = m_bms_basic_feedback;
        fault = m_bms_fault_feedback;
    }
    if (basic.m_sequence == m_last_bms_basic_sequence &&
        fault.m_sequence == m_last_bms_fault_sequence) {
        return;
    }

    const bool basic_timeout = !basic.m_valid || IsCacheStale(basic, m_bms_feedback_timeout_ms);
    const bool fault_timeout = !fault.m_valid || IsCacheStale(fault, m_bms_feedback_timeout_ms);
    std::optional<masc_chassis_can_sdk::BmsBasicFeedback> basic_value;
    std::optional<masc_chassis_can_sdk::BmsFaultFeedback> fault_value;
    if (!basic_timeout) {
        basic_value = basic.m_data;
    }
    if (!fault_timeout) {
        fault_value = fault.m_data;
    }
    const RosTime stamp = !basic_timeout ? basic.m_stamp : Now(this);
    Publish(m_bms_status_publisher, BuildBmsStatus(stamp, basic_timeout, basic_value, fault_value));
    m_last_bms_basic_sequence = basic.m_sequence;
    m_last_bms_fault_sequence = fault.m_sequence;
}

void ChassisRosDriverNode::PublishCommStatus() {
    rosmsg::CommStatus msg;
    msg.header = MakeHeader(Now(this));

    ConnectionState state;
    FailReason reason;
    {
        std::lock_guard<std::mutex> lock(m_connection_mutex);
        state = m_connection_state;
        reason = m_fail_reason;
    }
    const auto health = m_sdk.GetHealthSnapshot();
    msg.comm_state = ToRosCommState(state);
    msg.fail_reason = ToRosFailReason(reason);
    msg.motion_command_timeout_active = health.m_motion_command_timeout_active;
    msg.connection_attempt_count = health.m_connection_attempt_count;
    msg.transport_error_count = health.m_transport_error_count;
    msg.tx_error_count = health.m_tx_error_count;
    msg.rx_error_count = health.m_rx_error_count;
    if (health.m_version_info.has_value()) {
        for (std::size_t i = 0; i < health.m_version_info->m_uuid.size(); ++i) {
            msg.chassis_uuid[i] = health.m_version_info->m_uuid[i];
        }
        msg.chassis_hardware_version = health.m_version_info->m_hardware_version;
        msg.chassis_software_version = health.m_version_info->m_software_version;
        msg.chassis_protocol_version = health.m_version_info->m_protocol_version;
    }
    Publish(m_comm_status_publisher, msg);
}

void ChassisRosDriverNode::PublishDriveMotors() {
    PowerWheelCache wheels;
    std::uint64_t sequence = 0;
    {
        std::lock_guard<std::mutex> lock(m_cache_mutex);
        wheels = m_power_wheel_feedback;
        sequence = m_drive_motors_sequence;
    }
    if (sequence == m_last_drive_motors_published_sequence) {
        return;
    }

    rosmsg::DriveMotorArray array_msg;
    bool has_stamp = false;
    RosTime latest_stamp = Now(this);
    for (const auto &cache : wheels) {
        if (!cache.m_valid) continue;
        array_msg.motors.push_back(BuildDriveMotor(cache.m_stamp, cache.m_data));
        UpdateLatestStamp(cache, &latest_stamp, &has_stamp);
    }
    if (!has_stamp) {
        return;
    }
    array_msg.header = MakeHeader(has_stamp ? latest_stamp : Now(this));
    Publish(m_drive_motors_publisher, array_msg);
    m_last_drive_motors_published_sequence = sequence;
}

void ChassisRosDriverNode::PublishDriveMotorStatus() {
    PowerWheelDriverCache drivers;
    std::uint64_t sequence = 0;
    {
        std::lock_guard<std::mutex> lock(m_cache_mutex);
        drivers = m_power_wheel_driver_feedback;
        sequence = m_drive_motor_status_sequence;
    }
    if (sequence == m_last_drive_motor_status_published_sequence) {
        return;
    }

    rosmsg::DriveMotorStatusArray array_msg;
    bool has_stamp = false;
    RosTime latest_stamp = Now(this);
    for (const auto &cache : drivers) {
        if (!cache.m_valid) continue;
        array_msg.status.push_back(BuildDriveMotorStatus(cache.m_stamp, cache.m_data));
        UpdateLatestStamp(cache, &latest_stamp, &has_stamp);
    }
    if (!has_stamp) {
        return;
    }
    array_msg.header = MakeHeader(has_stamp ? latest_stamp : Now(this));
    Publish(m_drive_motor_status_publisher, array_msg);
    m_last_drive_motor_status_published_sequence = sequence;
}

void ChassisRosDriverNode::PublishServoMotors() {
    ServoCache servos;
    std::uint64_t sequence = 0;
    {
        std::lock_guard<std::mutex> lock(m_cache_mutex);
        servos = m_servo_feedback;
        sequence = m_servo_motors_sequence;
    }
    if (sequence == m_last_servo_motors_published_sequence) {
        return;
    }

    rosmsg::ServoMotorArray array_msg;
    bool has_stamp = false;
    RosTime latest_stamp = Now(this);
    for (const auto &cache : servos) {
        if (!cache.m_valid) continue;
        array_msg.motors.push_back(BuildServoMotor(cache.m_stamp, cache.m_data));
        UpdateLatestStamp(cache, &latest_stamp, &has_stamp);
    }
    if (!has_stamp) {
        return;
    }
    array_msg.header = MakeHeader(has_stamp ? latest_stamp : Now(this));
    Publish(m_servo_motors_publisher, array_msg);
    m_last_servo_motors_published_sequence = sequence;
}

void ChassisRosDriverNode::PublishServoMotorStatus() {
    ServoDriverCache drivers;
    std::uint64_t sequence = 0;
    {
        std::lock_guard<std::mutex> lock(m_cache_mutex);
        drivers = m_servo_driver_feedback;
        sequence = m_servo_motor_status_sequence;
    }
    if (sequence == m_last_servo_motor_status_published_sequence) {
        return;
    }

    rosmsg::ServoMotorStatusArray array_msg;
    bool has_stamp = false;
    RosTime latest_stamp = Now(this);
    for (const auto &cache : drivers) {
        if (!cache.m_valid) continue;
        array_msg.status.push_back(BuildServoMotorStatus(cache.m_stamp, cache.m_data));
        UpdateLatestStamp(cache, &latest_stamp, &has_stamp);
    }
    if (!has_stamp) {
        return;
    }
    array_msg.header = MakeHeader(has_stamp ? latest_stamp : Now(this));
    Publish(m_servo_motor_status_publisher, array_msg);
    m_last_servo_motor_status_published_sequence = sequence;
}

void ChassisRosDriverNode::PublishCanFrameStats() {
    rosmsg::CanFrameStatsArray array_msg;
    array_msg.header = MakeHeader(Now(this));
    const auto now = std::chrono::steady_clock::now();
    for (const auto can_id : m_tracked_can_ids) {
        const auto stats = m_sdk.GetFrameStats(can_id);
        if (!stats.has_value()) {
            continue;
        }
        rosmsg::CanFrameStats msg;
        msg.can_id = FormatCanId(stats->m_can_id);
        msg.rx_count = stats->m_rx_count;
        msg.parse_error_count = stats->m_parse_error_count;
        msg.drop_count = stats->m_drop_count;
        msg.frequency = stats->m_frequency_hz;
        if (stats->m_last_rx_time.has_value()) {
            msg.last_rx_age_ms = static_cast<std::uint64_t>(
                std::chrono::duration_cast<std::chrono::milliseconds>(now - *stats->m_last_rx_time)
                    .count());
        }
        array_msg.stats.push_back(msg);
    }
    Publish(m_can_frame_stats_publisher, array_msg);
}

void ChassisRosDriverNode::HandleSetMotionMode(
    const rosmsg::SetMotionMode::Request &request, rosmsg::SetMotionMode::Response &response) {
    if (!IsConnected()) {
        response.success = false;
        response.message = "chassis CAN SDK is not connected";
        return;
    }

    const auto mode = ToSdkMotionMode(request.motion_mode);
    if (!mode.has_value()) {
        response.success = false;
        response.message = "invalid motion mode";
        return;
    }
    response.success = m_sdk.SendMotionMode(*mode);
    response.message = response.success ? "motion mode command sent" : "failed to send motion mode";
}

void ChassisRosDriverNode::HandleClearFault(const rosmsg::ClearFault::Request &request,
                                            rosmsg::ClearFault::Response &response) {
    if (!IsConnected()) {
        response.success = false;
        response.message = "chassis CAN SDK is not connected";
        return;
    }
    response.success = m_sdk.SendFaultClear(request.fault_id);
    response.message = response.success ? "fault clear command sent" : "failed to send fault clear";
}

void ChassisRosDriverNode::HandleCalibrateServo(
    const rosmsg::CalibrateServo::Request &request, rosmsg::CalibrateServo::Response &response) {
    if (!IsConnected()) {
        response.success = false;
        response.message = "chassis CAN SDK is not connected";
        return;
    }
    response.success = m_sdk.SendCalibrateServo(request.servo_id);
    response.message =
        response.success ? "servo calibration command sent" : "failed to send servo calibration";
}

void ChassisRosDriverNode::SetConnectionState(ConnectionState state, FailReason reason) {
    std::lock_guard<std::mutex> lock(m_connection_mutex);
    m_connection_state = state;
    m_fail_reason = reason;
}

FailReason ChassisRosDriverNode::DetermineConnectFailReason() const {
    const auto health = m_sdk.GetHealthSnapshot();
    if (health.m_version_info.has_value() && !health.m_protocol_version_matched) {
        return FailReason::ProtocolVersionMismatch;
    }
    if (health.m_transport_error_count > 0) {
        return FailReason::TransportError;
    }
    return FailReason::VersionTimeout;
}

bool ChassisRosDriverNode::IsConnected() const {
    std::lock_guard<std::mutex> lock(m_connection_mutex);
    return m_connection_state == ConnectionState::Connected && m_sdk.IsConnected();
}

std::chrono::milliseconds ChassisRosDriverNode::PeriodFromHz(double hz) const {
    if (hz <= 0.0) {
        hz = 1.0;
    }
    return std::chrono::milliseconds(
        static_cast<int>(std::max(1.0, std::round(1000.0 / hz))));
}

std::vector<std::uint16_t> ChassisRosDriverNode::BuildTrackedCanIds() const {
    namespace protocol = masc_chassis_can_sdk::chassis_protocol;
    std::vector<std::uint16_t> ids = {
        protocol::kMotionFeedbackId,     protocol::kSystemFeedbackId,
        protocol::kVersionFeedbackId,    protocol::kBmsBasicFeedbackId,
        protocol::kBmsFaultFeedbackId,   protocol::kMotionModeFeedbackId,
    };
    for (std::uint16_t id = protocol::kPowerWheelFeedbackBeginId;
         id <= protocol::kPowerWheelFeedbackEndId; ++id) {
        ids.push_back(id);
    }
    for (std::uint16_t id = protocol::kPowerWheelDriverFeedbackBeginId;
         id <= protocol::kPowerWheelDriverFeedbackEndId; ++id) {
        ids.push_back(id);
    }
    for (std::uint16_t id = protocol::kServoFeedbackBeginId; id <= protocol::kServoFeedbackEndId;
         ++id) {
        ids.push_back(id);
    }
    for (std::uint16_t id = protocol::kServoDriverFeedbackBeginId;
         id <= protocol::kServoDriverFeedbackEndId; ++id) {
        ids.push_back(id);
    }
    return ids;
}

}  // namespace masc_chassis_ros_driver
