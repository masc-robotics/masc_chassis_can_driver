# Function: CAN SDK communication status and chassis identity/version data.
# Msg Name: CommStatus

std_msgs/Header header

uint8 COMM_STATE_UNKNOWN = 0
uint8 COMM_STATE_DISCONNECTED = 1
uint8 COMM_STATE_CONNECTING = 2
uint8 COMM_STATE_PROTOCOL_MISMATCH = 3
uint8 COMM_STATE_CONNECTED = 4

uint8 FAIL_REASON_NONE = 0
uint8 FAIL_REASON_PORT_OPEN_FAILED = 1
uint8 FAIL_REASON_VERSION_TIMEOUT = 2
uint8 FAIL_REASON_PROTOCOL_VERSION_MISMATCH = 3
uint8 FAIL_REASON_READ_ERROR = 4
uint8 FAIL_REASON_WRITE_ERROR = 5
uint8 FAIL_REASON_TRANSPORT_ERROR = 6
uint8 FAIL_REASON_UNKNOWN = 255

uint8 comm_state                    # 单位：无，CAN 通讯状态，见 COMM_STATE_* 常量
uint8 fail_reason                   # 单位：无，通讯失败原因，见 FAIL_REASON_* 常量
bool motion_command_timeout_active  # 单位：无，运动控制命令是否处于超时保护状态

uint64 connection_attempt_count     # 单位：次，连接尝试次数
uint64 transport_error_count        # 单位：次，CAN transport 错误次数
uint64 tx_error_count               # 单位：次，发送错误次数
uint64 rx_error_count               # 单位：次，接收错误次数

uint8[5] chassis_uuid               # 单位：无，底盘 UUID
uint8 chassis_hardware_version      # 单位：无，硬件版本
uint8 chassis_software_version      # 单位：无，软件版本
uint8 chassis_protocol_version      # 单位：无，通讯协议版本
