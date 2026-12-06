# 模拟 MCU 上行：大 Yaw 状态与缩头反馈（对齐 sentry/common/types/packet_sentry_receive.hpp 0x04 SentryBigYawState）
# 单位铁律：弧度 (rad)、弧度/秒 (rad/s)
std_msgs/Header header

float32 big_yaw_error_to_chassis   # 大 yaw 相对底盘正前方的编码器偏角 (rad, [-pi, pi])
float32 big_yaw                    # 大 yaw 世界系绝对航向角 (rad, [0, 2pi))
float32 big_yaw_speed              # 大 yaw 世界系角速度 (rad/s)
uint8 little_yaw_state             # 0 = DOWN (缩头完成可过洞), 1 = UP (常规抬头)

# 仿真调试扩展状态（便于观察停稳→归零→折叠互锁过程）
uint8 FSM_UP = 0
uint8 FSM_ALIGNING = 1
uint8 FSM_FOLDING = 2
uint8 FSM_DOWN = 3
uint8 FSM_UNFOLDING = 4
uint8 fsm_state                    # 当前 MCU 缩头互锁状态机阶段
bool spin_active                   # 底盘小陀螺当前是否激活
