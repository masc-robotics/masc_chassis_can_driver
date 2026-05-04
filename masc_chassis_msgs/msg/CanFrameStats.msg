# Function: Receive and parse statistics for one CAN ID.
# Msg Name: CanFrameStats

std_msgs/Header header

uint16 can_id                         # 单位：无，CAN ID
uint64 rx_count                       # 单位：帧，接收成功次数
uint64 parse_error_count              # 单位：帧，解析失败次数
uint64 drop_count                     # 单位：帧，丢弃次数
float64 frequency                     # 单位：Hz，接收频率

bool has_last_rx_time                 # 单位：无，是否记录最后接收时间
builtin_interfaces/Time last_rx_time  # 单位：无，最后接收时间
