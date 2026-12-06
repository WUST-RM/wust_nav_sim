# 模拟 MCU 下行：导航运动与缩头指令（对齐 sentry/common/types/packet_sentry_send.hpp 0x02 SendNavCmdData）
# 速度基于大 Yaw 系；MCU 自行投影到底盘。缩头完成 (DOWN) 后底盘 wz 与大 Yaw 同步。
std_msgs/Header header

float32 vx                         # 大 yaw 系 x 线速度 (m/s)
float32 vy                         # 大 yaw 系 y 线速度 (m/s)
float32 wz                         # 大 yaw 期望角速度 (rad/s)
uint8 LITTLE_YAW_DOWN = 0          # 请求缩头（触发 停稳→error=0→折叠）
uint8 LITTLE_YAW_UP = 1            # 请求常规抬头
uint8 target_little_yaw_state      # 0 = DOWN, 1 = UP
