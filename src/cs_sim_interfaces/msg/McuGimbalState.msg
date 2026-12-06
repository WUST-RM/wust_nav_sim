# 模拟 MCU 上行：云台姿态与大 Yaw 系线速度反馈（对齐 sentry/common/types/packet_sentry_receive.hpp 0x02 SentryReceiveData）
# 坐标系定义：+x 前，+y 左，+z 上；ZYX 欧拉角 (+yaw 左，+pitch 下，+roll 右倾)；全 SI 国际单位
std_msgs/Header header

float32 yaw                        # 云台世界系 yaw (rad)
float32 pitch                      # 云台 pitch (rad, +下/-上)
float32 roll                       # 云台 roll (rad, +右倾)
float32 vyaw                       # 云台 yaw 角速度 (rad/s)
float32 vpitch                     # 云台 pitch 角速度 (rad/s)
float32 vroll                      # 云台 roll 角速度 (rad/s)

float32 vx                         # 线速度 x，大 yaw 系 (m/s)
float32 vy                         # 线速度 y，大 yaw 系 (m/s)
float32 vz                         # 线速度 z (m/s)
float32 chassis_wz                 # 底盘实测自转角速度 (rad/s)

float32 last_shoot_speed           # 上一发弹速 (m/s)
uint8 detect_color                 # 0 red, 1 blue
uint32 bullet_count                # 累计发弹计数
