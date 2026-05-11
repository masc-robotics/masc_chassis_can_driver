# Function: Chassis runtime status from motion mode and system info feedback.
# Msg Name: ChassisStatus

std_msgs/Header header

uint8 MOTION_MODE_PARK = 0
uint8 MOTION_MODE_FOUR_WHEEL_STEER = 1
uint8 MOTION_MODE_ACKERMANN = 2
uint8 MOTION_MODE_SPIN = 3
uint8 MOTION_MODE_LATERAL = 4
uint8 MOTION_MODE_DIAGONAL = 5

uint8 CHASSIS_STATE_UNKNOWN = 0
uint8 CHASSIS_STATE_ESTOP = 1
uint8 CHASSIS_STATE_FAULT = 2
uint8 CHASSIS_STATE_LOW_BATTERY = 3
uint8 CHASSIS_STATE_CHARGING = 4
uint8 CHASSIS_STATE_READY = 5
uint8 CHASSIS_STATE_REMOTE_CONTROL = 6
uint8 CHASSIS_STATE_COMM_CONTROL = 7
uint8 CHASSIS_STATE_OBSTACLE = 8

uint8 chassis_state            # 单位：无，底盘显示状态，见 CHASSIS_STATE_* 常量
uint8 current_motion_mode      # 单位：无，当前底盘运动模式，见 MOTION_MODE_* 常量
bool motion_mode_switching     # 单位：无，是否处于运动模式切换中
uint32 raw_chassis_state       # 单位：无，底盘状态 bitfield 原始值
uint32 chassis_fault           # 单位：无，底盘故障码 bitfield/raw code
bool   charging_station_docked # Charging station docked
