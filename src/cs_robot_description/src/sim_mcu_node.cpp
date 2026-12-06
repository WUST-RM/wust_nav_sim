// ===========================================================================
// 模拟下位机 MCU 节点 (sim_mcu_node)
//
// 职责：
//   1. 模拟比赛真实电控动力学：
//      - 抬头态 (UP)：底盘按 chassis_spin_wz 常驻小陀螺，大 Yaw (0_joint) 反向抵消底盘并在世界系
//        叠加巡扫角速度或上位机 wz，使规划基准大 Yaw 持续变化；上位机大 Yaw 系 (vx, vy) 实时投影到底盘系。
//      - 缩头互锁状态机 (UP -> ALIGNING -> FOLDING -> DOWN -> UNFOLDING)：
//        收到缩头请求 -> 立刻停小陀螺并刹停底盘 -> 将 big_yaw_error_to_chassis 拉到最近的 2*pi 零位
//        -> 确认停稳且 |error|≈0 后才执行 1/2/3_joint 折叠 -> 折叠到位后才上行 little_yaw_state = 0 (DOWN)
//        -> DOWN 态锁死大 Yaw 与底盘同步行进过洞 -> 收到抬头请求且展开到位后才恢复小陀螺。
//   2. ROS2 话题上行（对齐 sentry/src/common/types/packet_sentry_receive.hpp，全 SI 单位）：
//      - /mcu/big_yaw_state  (cs_sim_interfaces/msg/McuBigYawState)  <- 对应 0x04 SentryBigYawState
//      - /mcu/gimbal_state   (cs_sim_interfaces/msg/McuGimbalState)  <- 对应 0x02 SentryReceiveData
//      - /mcu/fold_state     (std_msgs/msg/Bool)                <- 缩头到位布尔快捷反馈（不与 astar String 话题冲突）
//   3. ROS2 话题下行（对齐 packet_sentry_send.hpp + 兼容现有遥控/导航）：
//      - /mcu/nav_cmd        (cs_sim_interfaces/msg/McuNavCmd)       <- 对应 0x02 SendNavCmdData
//      - /mcu/spin_enable    (std_msgs/msg/Bool)                <- 运行时动态开关底盘小陀螺
//      - /cmd_vel            (geometry_msgs/msg/Twist)          <- 兼容键盘遥控与 pure_tracker（大 Yaw 系）
//      - /fold, /lk/plan/fold_cmd (std_msgs/msg/Bool)           <- 兼容缩头指令
//      - /gimbal_pitch (Float64), /shoot (Int32)                <- 兼容 Pitch 与发弹测试
// ===========================================================================

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <string>
#include <vector>

#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/float64.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <std_msgs/msg/int32.hpp>

#include "cs_sim_interfaces/msg/mcu_big_yaw_state.hpp"
#include "cs_sim_interfaces/msg/mcu_gimbal_state.hpp"
#include "cs_sim_interfaces/msg/mcu_nav_cmd.hpp"

namespace cs_controller {

class SimMcuNode : public rclcpp::Node {
public:
    explicit SimMcuNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions())
    : Node("sim_mcu_node", options)
    {
        robot_name_ = declare_parameter<std::string>("robot_name", "rm92");
        control_rate_hz_ = declare_parameter<double>("control_rate_hz", 100.0);

        spin_enabled_ = declare_parameter<bool>("spin_enabled", true);
        chassis_spin_wz_ = declare_parameter<double>("chassis_spin_wz", 3.0);
        big_yaw_patrol_wz_ = declare_parameter<double>("big_yaw_patrol_wz", -0.6);
        big_yaw_max_speed_ = declare_parameter<double>("big_yaw_max_speed", 18.0);
        big_yaw_phase_kp_ = declare_parameter<double>("big_yaw_phase_kp", 8.0);
        align_yaw_speed_ = declare_parameter<double>("align_yaw_speed", 10.0);
        odom_pred_max_dt_ = declare_parameter<double>("odom_pred_max_dt", 0.04);

        unfold_pos_ = declare_parameter<std::vector<double>>("unfold_positions", {1.0, 0.0, -1.0});
        fold_pos_ = declare_parameter<std::vector<double>>("fold_positions", {0.0, 0.0, 0.0});
        fold_speed_ = declare_parameter<double>("fold_speed", 1.5);
        stop_lin_vel_tol_ = declare_parameter<double>("stop_lin_vel_tol", 0.05);
        stop_ang_vel_tol_ = declare_parameter<double>("stop_ang_vel_tol", 0.08);
        align_error_tol_ = declare_parameter<double>("align_error_tol", 0.03);
        align_vel_tol_ = declare_parameter<double>("align_vel_tol", 0.25);
        align_hold_time_ = declare_parameter<double>("align_hold_time", 0.05);
        fold_joint_tol_ = declare_parameter<double>("fold_joint_tol", 0.06);

        pitch_speed_ = declare_parameter<double>("gimbal_pitch_speed", 10.0);
        pitch_min_ = declare_parameter<double>("gimbal_pitch_min", -0.45);
        pitch_max_ = declare_parameter<double>("gimbal_pitch_max", 0.45);
        last_shoot_speed_ = static_cast<float>(declare_parameter<double>("default_shoot_speed", 25.0));
        detect_color_ = static_cast<uint8_t>(declare_parameter<int>("detect_color", 0));
        nav_cmd_timeout_ = declare_parameter<double>("nav_cmd_timeout", 0.5);

        if (unfold_pos_.size() != 3 || fold_pos_.size() != 3) {
            throw std::invalid_argument(
                "unfold_positions / fold_positions 必须是 3 个值 [1_joint, 2_joint, 3_joint]");
        }
        fold_cmd_pos_ = unfold_pos_;

        const std::string chassis_cmd_topic = "/" + robot_name_ + "/cmd_vel";
        const std::string chassis_odom_topic = "/" + robot_name_ + "/chassis_odometry_gt";
        const std::string gimbal_imu_topic = "/" + robot_name_ + "/gimbal_imu";

        // 执行器输出（Gazebo 底盘与云台控制器）
        chassis_twist_pub_ = create_publisher<geometry_msgs::msg::Twist>(chassis_cmd_topic, 10);
        gimbal_pos_pub_ = create_publisher<std_msgs::msg::Float64MultiArray>(
            "/gimbal_position_controller/commands", 10);
        gimbal_yaw_pub_ = create_publisher<std_msgs::msg::Float64MultiArray>(
            "/gimbal_yaw_controller/commands", 10);
        shooter_fire_pub_ = create_publisher<std_msgs::msg::Int32>(
            "/" + robot_name_ + "/small_shooter/shoot", 10);

        // MCU 上行发布（对应 0x04 / 0x02 + 布尔缩头反馈）
        big_yaw_pub_ = create_publisher<cs_sim_interfaces::msg::McuBigYawState>("/mcu/big_yaw_state", 20);
        gimbal_state_pub_ = create_publisher<cs_sim_interfaces::msg::McuGimbalState>("/mcu/gimbal_state", 20);
        fold_state_pub_ = create_publisher<std_msgs::msg::Bool>("/mcu/fold_state", 10);

        // 仿真真值传感订阅
        odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
            chassis_odom_topic, rclcpp::SensorDataQoS(),
            [this](const nav_msgs::msg::Odometry::SharedPtr m) { onOdom(*m); });
        joint_sub_ = create_subscription<sensor_msgs::msg::JointState>(
            "/joint_states", rclcpp::SensorDataQoS(),
            [this](const sensor_msgs::msg::JointState::SharedPtr m) { onJointState(*m); });
        gimbal_imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
            gimbal_imu_topic, rclcpp::SensorDataQoS(),
            [this](const sensor_msgs::msg::Imu::SharedPtr m) { onGimbalImu(*m); });

        // MCU 下行指令订阅
        mcu_nav_sub_ = create_subscription<cs_sim_interfaces::msg::McuNavCmd>(
            "/mcu/nav_cmd", 10,
            [this](const cs_sim_interfaces::msg::McuNavCmd::SharedPtr m) {
                if (!std::isfinite(m->vx) || !std::isfinite(m->vy) || !std::isfinite(m->wz)) {
                    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000,
                                         "忽略含 NaN/Inf 的 /mcu/nav_cmd");
                    return;
                }
                nav_vx_big_ = m->vx;
                nav_vy_big_ = m->vy;
                nav_wz_ = m->wz;
                last_nav_cmd_wall_s_ = wallNowS();
                want_fold_ = (m->target_little_yaw_state == cs_sim_interfaces::msg::McuNavCmd::LITTLE_YAW_DOWN);
            });

        spin_enable_sub_ = create_subscription<std_msgs::msg::Bool>(
            "/mcu/spin_enable", 10,
            [this](const std_msgs::msg::Bool::SharedPtr m) {
                if (m->data != spin_enabled_) {
                    spin_enabled_ = m->data;
                    RCLCPP_INFO(get_logger(), "底盘小陀螺已%s (chassis_spin_wz=%.2f rad/s)",
                                spin_enabled_ ? "开启" : "关闭", chassis_spin_wz_);
                }
            });

        // 兼容现有键盘遥控与导航话题
        cmd_vel_sub_ = create_subscription<geometry_msgs::msg::Twist>(
            "cmd_vel", 10,
            [this](const geometry_msgs::msg::Twist::SharedPtr m) {
                if (!std::isfinite(m->linear.x) || !std::isfinite(m->linear.y) ||
                    !std::isfinite(m->angular.z)) {
                    return;
                }
                nav_vx_big_ = m->linear.x;
                nav_vy_big_ = m->linear.y;
                nav_wz_ = m->angular.z;
                last_nav_cmd_wall_s_ = wallNowS();
            });
        fold_sub_ = create_subscription<std_msgs::msg::Bool>(
            "fold", 10,
            [this](const std_msgs::msg::Bool::SharedPtr m) { want_fold_ = m->data; });
        plan_fold_sub_ = create_subscription<std_msgs::msg::Bool>(
            "/lk/plan/fold_cmd", 10,
            [this](const std_msgs::msg::Bool::SharedPtr m) { want_fold_ = m->data; });
        pitch_sub_ = create_subscription<std_msgs::msg::Float64>(
            "gimbal_pitch", 10,
            [this](const std_msgs::msg::Float64::SharedPtr m) {
                if (std::isfinite(m->data)) {
                    pitch_target_ = std::clamp(m->data, pitch_min_, pitch_max_);
                }
            });
        shoot_sub_ = create_subscription<std_msgs::msg::Int32>(
            "shoot", 10,
            [this](const std_msgs::msg::Int32::SharedPtr m) {
                if (m->data > 0) {
                    bullet_count_ += static_cast<uint32_t>(m->data);
                    shooter_fire_pub_->publish(*m);
                }
            });

        const auto period = std::chrono::duration<double>(1.0 / std::max(10.0, control_rate_hz_));
        // 使用节点时钟（use_sim_time=true 时严格锁相 Gazebo /clock），消除 wall_timer 与仿真时钟拍频导致的 0_joint 抖动尖峰
        timer_ = rclcpp::create_timer(
            this, get_clock(),
            std::chrono::duration_cast<std::chrono::nanoseconds>(period),
            [this]() { tick(); });

        RCLCPP_INFO(
            get_logger(),
            "SimMcuNode 启动: robot=%s | 小陀螺=%s (%.2f rad/s) | 大Yaw巡扫=%.2f rad/s | "
            "缩头归零门控 |err|<=%.3f rad, |v|<=%.2f m/s, |wc|<=%.2f rad/s",
            robot_name_.c_str(), spin_enabled_ ? "ON" : "OFF",
            chassis_spin_wz_, big_yaw_patrol_wz_,
            align_error_tol_, stop_lin_vel_tol_, stop_ang_vel_tol_);
    }

private:
    enum class FsmState : uint8_t {
        UP = cs_sim_interfaces::msg::McuBigYawState::FSM_UP,
        ALIGNING = cs_sim_interfaces::msg::McuBigYawState::FSM_ALIGNING,
        FOLDING = cs_sim_interfaces::msg::McuBigYawState::FSM_FOLDING,
        DOWN = cs_sim_interfaces::msg::McuBigYawState::FSM_DOWN,
        UNFOLDING = cs_sim_interfaces::msg::McuBigYawState::FSM_UNFOLDING
    };

    static const char * fsmName(FsmState s)
    {
        switch (s) {
            case FsmState::UP:        return "UP";
            case FsmState::ALIGNING:  return "ALIGNING";
            case FsmState::FOLDING:   return "FOLDING";
            case FsmState::DOWN:      return "DOWN";
            case FsmState::UNFOLDING: return "UNFOLDING";
        }
        return "UNKNOWN";
    }

    static double wrapPi(double a)
    {
        return std::atan2(std::sin(a), std::cos(a));
    }

    static double wrap2Pi(double a)
    {
        constexpr double kTwoPi = 2.0 * M_PI;
        double r = std::fmod(a, kTwoPi);
        if (r < 0.0) r += kTwoPi;
        return r;
    }

    static double nearestTwoPiMultiple(double angle)
    {
        constexpr double kTwoPi = 2.0 * M_PI;
        return std::round(angle / kTwoPi) * kTwoPi;
    }

    static double wallNowS()
    {
        return std::chrono::duration<double>(
            std::chrono::steady_clock::now().time_since_epoch()).count();
    }

    void setFsmState(FsmState next)
    {
        if (next == fsm_) return;
        RCLCPP_INFO(
            get_logger(),
            "MCU 状态切换: %s -> %s | big_yaw_err=%+.3f rad, chassis_v=%.2f m/s, chassis_wz=%+.2f rad/s",
            fsmName(fsm_), fsmName(next),
            wrapPi(q0_meas_), std::hypot(chassis_vx_meas_, chassis_vy_meas_), chassis_wz_meas_);
        fsm_ = next;
    }

    void onOdom(const nav_msgs::msg::Odometry & m)
    {
        const auto & q = m.pose.pose.orientation;
        const double siny = 2.0 * (q.w * q.z + q.x * q.y);
        const double cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);
        const double yaw_wrapped = std::atan2(siny, cosy);

        if (!have_odom_) {
            chassis_yaw_unwrapped_ = yaw_wrapped;
            last_chassis_yaw_wrapped_ = yaw_wrapped;
            have_odom_ = true;
        } else {
            const double dy = wrapPi(yaw_wrapped - last_chassis_yaw_wrapped_);
            chassis_yaw_unwrapped_ += dy;
            last_chassis_yaw_wrapped_ = yaw_wrapped;
        }

        chassis_vx_meas_ = m.twist.twist.linear.x;
        chassis_vy_meas_ = m.twist.twist.linear.y;
        chassis_vz_meas_ = m.twist.twist.linear.z;
        chassis_wz_meas_ = m.twist.twist.angular.z;
        const double msg_s = rclcpp::Time(m.header.stamp).seconds();
        last_odom_sim_s_ = (msg_s > 0.0) ? msg_s : this->now().seconds();
    }

    void onJointState(const sensor_msgs::msg::JointState & m)
    {
        for (size_t i = 0; i < m.name.size(); ++i) {
            const double pos = (i < m.position.size()) ? m.position[i] : 0.0;
            const double vel = (i < m.velocity.size()) ? m.velocity[i] : 0.0;
            if (m.name[i] == "0_joint") {
                q0_meas_ = pos;
                q0_vel_meas_ = vel;
                have_q0_ = true;
            } else if (m.name[i] == "1_joint") {
                fold_meas_[0] = pos;
                have_fold_meas_[0] = true;
            } else if (m.name[i] == "2_joint") {
                fold_meas_[1] = pos;
                have_fold_meas_[1] = true;
            } else if (m.name[i] == "3_joint") {
                fold_meas_[2] = pos;
                have_fold_meas_[2] = true;
            }
        }
    }

    void onGimbalImu(const sensor_msgs::msg::Imu & m)
    {
        const auto & q = m.orientation;
        // 标准 REP-103 ZYX 欧拉角：+yaw 左, +pitch 下, +roll 右倾
        const double sinr_cosp = 2.0 * (q.w * q.x + q.y * q.z);
        const double cosr_cosp = 1.0 - 2.0 * (q.x * q.x + q.y * q.y);
        gimbal_roll_ = std::atan2(sinr_cosp, cosr_cosp);

        const double sinp = std::clamp(2.0 * (q.w * q.y - q.z * q.x), -1.0, 1.0);
        gimbal_pitch_ = std::asin(sinp);

        const double siny_cosp = 2.0 * (q.w * q.z + q.x * q.y);
        const double cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);
        gimbal_yaw_ = std::atan2(siny_cosp, cosy_cosp);

        gimbal_vroll_ = m.angular_velocity.x;
        gimbal_vpitch_ = m.angular_velocity.y;
        gimbal_vyaw_ = m.angular_velocity.z;
        have_gimbal_imu_ = true;
    }

    bool foldJointsReached(const std::vector<double> & target) const
    {
        for (size_t i = 0; i < 3; ++i) {
            if (std::abs(fold_cmd_pos_[i] - target[i]) > 1e-3) return false;
            if (!have_fold_meas_[i]) return false;
            if (std::abs(fold_meas_[i] - target[i]) > fold_joint_tol_) return false;
        }
        return true;
    }

    void tick()
    {
        const rclcpp::Time stamp = this->now();
        const double sim_s = stamp.seconds();

        // 计算仿真步长 dt（仿真暂停时 dt = 0，避免目标角度空转积分）
        double dt = 0.0;
        if (have_last_sim_s_) {
            dt = sim_s - last_sim_s_;
            if (dt < 0.0 || dt > 0.2) {
                dt = 0.01;
            }
        } else if (sim_s > 0.0) {
            have_last_sim_s_ = true;
            dt = 0.01;
        }
        last_sim_s_ = sim_s;

        // 等待 odom、0_joint 与 gimbal_yaw_controller 全部就绪后再启动小陀螺与闭环控制，
        // 避免控制器激活前空转积分或首帧目标跳变导致 0_joint 瞬间猛抽
        const bool yaw_ctrl_ready = (gimbal_yaw_pub_->get_subscription_count() > 0);
        if (!have_odom_ || !have_q0_ || !yaw_ctrl_ready) {
            if (have_q0_) {
                q0_cmd_ = q0_meas_;
            }
            publishActuators(0.0, 0.0, 0.0, q0_cmd_, unfold_pos_, 0.0);
            return;
        }

        // 用 50Hz odom 的角速度向当前 100Hz 时刻做小步相位预测，消除大 Yaw 反向稳像的 20ms 阶梯抖动
        const double pred_dt = std::clamp(sim_s - last_odom_sim_s_, 0.0, odom_pred_max_dt_);
        const double chassis_yaw_pred = chassis_yaw_unwrapped_ + chassis_wz_meas_ * pred_dt;

        if (!seeded_) {
            q0_cmd_ = q0_meas_;
            big_yaw_world_target_ = chassis_yaw_pred + q0_meas_;
            seeded_ = true;
        }

        // 检查下行速度看门狗（超时仅归零平移/指令 wz，不关闭小陀螺与巡扫）
        const bool cmd_fresh = (wallNowS() - last_nav_cmd_wall_s_) <= nav_cmd_timeout_;
        const double cmd_vx_big = cmd_fresh ? nav_vx_big_ : 0.0;
        const double cmd_vy_big = cmd_fresh ? nav_vy_big_ : 0.0;
        const double cmd_wz = cmd_fresh ? nav_wz_ : 0.0;

        double out_chassis_vx = 0.0;
        double out_chassis_vy = 0.0;
        double out_chassis_wz = 0.0;
        bool spin_active = false;
        double pitch_goal = 0.0;
        const std::vector<double> * fold_target_ptr = &unfold_pos_;

        // ==================== 5 状态缩头互锁状态机 ====================
        switch (fsm_) {
            case FsmState::UP: {
                if (want_fold_) {
                    // 进入 ALIGNING：锁定最近的 2*pi 零位（最大归零行程 <= pi），立刻停底盘
                    q0_align_target_ = nearestTwoPiMultiple(q0_cmd_);
                    align_stable_s_ = 0.0;
                    setFsmState(FsmState::ALIGNING);
                    break;
                }

                // 1. 底盘小陀螺 + 大 Yaw 系平移速度投影到底盘系
                spin_active = spin_enabled_;
                out_chassis_wz = spin_enabled_ ? chassis_spin_wz_ : 0.0;
                const double cq = std::cos(q0_meas_);
                const double sq = std::sin(q0_meas_);
                out_chassis_vx = cq * cmd_vx_big - sq * cmd_vy_big;
                out_chassis_vy = sq * cmd_vx_big + cq * cmd_vy_big;

                // 2. 大 Yaw 世界系期望角速度（有上位机 wz 时优先响应，否则按巡扫角速度反旋）
                const double world_wz = (std::abs(cmd_wz) > 1e-4) ? cmd_wz : big_yaw_patrol_wz_;
                big_yaw_world_target_ += world_wz * dt;

                // 3. 速度前馈 + 柔和锁相更新连续 0_joint（避免 50Hz odom 步进直接拉跳 100Hz 位置目标产生切向加速度尖峰）
                const double phase_err = big_yaw_world_target_ - (chassis_yaw_pred + q0_cmd_);
                const double dq_ff = world_wz - chassis_wz_meas_;
                const double dq_cmd = std::clamp(
                    dq_ff + big_yaw_phase_kp_ * phase_err,
                    -big_yaw_max_speed_, big_yaw_max_speed_);
                q0_cmd_ += dq_cmd * dt;

                fold_target_ptr = &unfold_pos_;
                pitch_goal = pitch_target_;
                break;
            }

            case FsmState::ALIGNING: {
                if (!want_fold_) {
                    big_yaw_world_target_ = chassis_yaw_pred + q0_meas_;
                    q0_cmd_ = q0_meas_;
                    setFsmState(FsmState::UP);
                    break;
                }

                // 强制停车 & 停小陀螺
                out_chassis_vx = 0.0;
                out_chassis_vy = 0.0;
                out_chassis_wz = 0.0;
                fold_target_ptr = &unfold_pos_;
                pitch_goal = 0.0;

                // 将大 Yaw 拉到最近的 2*pi 零位，使 big_yaw_error_to_chassis -> 0
                const double step = align_yaw_speed_ * dt;
                q0_cmd_ += std::clamp(q0_align_target_ - q0_cmd_, -step, step);

                const double lin_speed = std::hypot(chassis_vx_meas_, chassis_vy_meas_);
                const double err = std::abs(wrapPi(q0_meas_));
                const bool chassis_stopped =
                    (lin_speed <= stop_lin_vel_tol_) && (std::abs(chassis_wz_meas_) <= stop_ang_vel_tol_);
                const bool yaw_aligned =
                    (err <= align_error_tol_) &&
                    (std::abs(q0_vel_meas_) <= align_vel_tol_) &&
                    (std::abs(q0_cmd_ - q0_align_target_) <= 1e-3);

                if (chassis_stopped && yaw_aligned) {
                    align_stable_s_ += dt;
                    if (align_stable_s_ >= align_hold_time_) {
                        setFsmState(FsmState::FOLDING);
                    }
                } else {
                    align_stable_s_ = 0.0;
                }
                break;
            }

            case FsmState::FOLDING: {
                if (!want_fold_) {
                    setFsmState(FsmState::UNFOLDING);
                    break;
                }

                // 折叠过程中继续锁死底盘静止与 error=0
                out_chassis_vx = 0.0;
                out_chassis_vy = 0.0;
                out_chassis_wz = 0.0;
                q0_cmd_ = q0_align_target_;
                fold_target_ptr = &fold_pos_;
                pitch_goal = 0.0;

                if (foldJointsReached(fold_pos_)) {
                    setFsmState(FsmState::DOWN);
                }
                break;
            }

            case FsmState::DOWN: {
                if (!want_fold_) {
                    setFsmState(FsmState::UNFOLDING);
                    break;
                }

                // 缩头完成：大 Yaw 锁死在 error=0，底盘停止小陀螺并与大 Yaw 同步行进/转向
                q0_cmd_ = q0_align_target_;
                fold_target_ptr = &fold_pos_;
                pitch_goal = 0.0;

                const double cq = std::cos(q0_meas_);
                const double sq = std::sin(q0_meas_);
                out_chassis_vx = cq * cmd_vx_big - sq * cmd_vy_big;
                out_chassis_vy = sq * cmd_vx_big + cq * cmd_vy_big;
                out_chassis_wz = cmd_wz;
                break;
            }

            case FsmState::UNFOLDING: {
                if (want_fold_) {
                    setFsmState(FsmState::FOLDING);
                    break;
                }

                // 展开期间停稳且保持对齐，避免展开途中刮擦洞顶
                out_chassis_vx = 0.0;
                out_chassis_vy = 0.0;
                out_chassis_wz = 0.0;
                q0_cmd_ = q0_align_target_;
                fold_target_ptr = &unfold_pos_;
                pitch_goal = 0.0;

                if (foldJointsReached(unfold_pos_)) {
                    big_yaw_world_target_ = chassis_yaw_pred + q0_meas_;
                    q0_cmd_ = q0_meas_;
                    setFsmState(FsmState::UP);
                }
                break;
            }
        }

        // 平滑插值折叠关节 [1_joint, 2_joint, 3_joint] 与 Pitch
        const double fold_step = fold_speed_ * dt;
        for (size_t i = 0; i < 3; ++i) {
            const double err = (*fold_target_ptr)[i] - fold_cmd_pos_[i];
            fold_cmd_pos_[i] += std::clamp(err, -fold_step, fold_step);
        }
        const double pitch_step = pitch_speed_ * dt;
        pitch_cmd_ += std::clamp(pitch_goal - pitch_cmd_, -pitch_step, pitch_step);

        // 下发执行器指令
        publishActuators(
            out_chassis_vx, out_chassis_vy, out_chassis_wz,
            q0_cmd_, fold_cmd_pos_, pitch_cmd_);

        // 发布 MCU 上行状态
        publishUplink(stamp, chassis_yaw_pred, spin_active);
    }

    void publishActuators(
        double vx_chassis, double vy_chassis, double wz_chassis,
        double q0_cmd, const std::vector<double> & fold_pos, double pitch_cmd)
    {
        geometry_msgs::msg::Twist tw;
        tw.linear.x = vx_chassis;
        tw.linear.y = vy_chassis;
        tw.angular.z = wz_chassis;
        chassis_twist_pub_->publish(tw);

        std_msgs::msg::Float64MultiArray y;
        y.data = {q0_cmd};
        gimbal_yaw_pub_->publish(y);

        std_msgs::msg::Float64MultiArray g;
        g.data = {
            fold_pos[0],
            fold_pos[1],
            std::clamp(fold_pos[2] + pitch_cmd, -M_PI, M_PI)
        };
        gimbal_pos_pub_->publish(g);
    }

    void publishUplink(const rclcpp::Time & stamp, double chassis_yaw_pred, bool spin_active)
    {
        // 1. /mcu/big_yaw_state（对应 0x04 SentryBigYawState）
        const double big_yaw_err = wrapPi(q0_meas_);
        const double big_yaw_world = wrap2Pi(chassis_yaw_pred + q0_meas_);
        const double big_yaw_speed = chassis_wz_meas_ + q0_vel_meas_;
        // 只有完全处于 DOWN 态才报 0 (缩头完成可过洞)；ALIGNING/FOLDING 期间仍报 1，防止上位机提前冲洞
        const uint8_t little_yaw_state = (fsm_ == FsmState::DOWN) ? 0 : 1;

        cs_sim_interfaces::msg::McuBigYawState by;
        by.header.stamp = stamp;
        by.header.frame_id = "gimbal_yaw_link";
        by.big_yaw_error_to_chassis = static_cast<float>(big_yaw_err);
        by.big_yaw = static_cast<float>(big_yaw_world);
        by.big_yaw_speed = static_cast<float>(big_yaw_speed);
        by.little_yaw_state = little_yaw_state;
        by.fsm_state = static_cast<uint8_t>(fsm_);
        by.spin_active = spin_active;
        big_yaw_pub_->publish(by);

        // 2. /lk/plan/fold_state（兼容 lk_navigation：true 表示已完成缩头）
        std_msgs::msg::Bool fs;
        fs.data = (little_yaw_state == 0);
        fold_state_pub_->publish(fs);

        // 3. /mcu/gimbal_state（对应 0x02 SentryReceiveData）
        // 底盘系线速度投影到大 Yaw 系：v_big = Rz(-q0) * v_chassis
        const double cq = std::cos(q0_meas_);
        const double sq = std::sin(q0_meas_);
        const double vx_big = cq * chassis_vx_meas_ + sq * chassis_vy_meas_;
        const double vy_big = -sq * chassis_vx_meas_ + cq * chassis_vy_meas_;

        cs_sim_interfaces::msg::McuGimbalState gs;
        gs.header.stamp = stamp;
        gs.header.frame_id = "gimbal_pitch_link";
        if (have_gimbal_imu_) {
            gs.yaw = static_cast<float>(gimbal_yaw_);
            gs.pitch = static_cast<float>(gimbal_pitch_);
            gs.roll = static_cast<float>(gimbal_roll_);
            gs.vyaw = static_cast<float>(gimbal_vyaw_);
            gs.vpitch = static_cast<float>(gimbal_vpitch_);
            gs.vroll = static_cast<float>(gimbal_vroll_);
        } else {
            gs.yaw = static_cast<float>(wrapPi(big_yaw_world));
            gs.pitch = static_cast<float>(pitch_cmd_);
            gs.roll = 0.0f;
            gs.vyaw = static_cast<float>(big_yaw_speed);
            gs.vpitch = 0.0f;
            gs.vroll = 0.0f;
        }
        gs.vx = static_cast<float>(vx_big);
        gs.vy = static_cast<float>(vy_big);
        gs.vz = static_cast<float>(chassis_vz_meas_);
        gs.chassis_wz = static_cast<float>(chassis_wz_meas_);
        gs.last_shoot_speed = last_shoot_speed_;
        gs.detect_color = detect_color_;
        gs.bullet_count = bullet_count_;
        gimbal_state_pub_->publish(gs);
    }

    // 参数
    std::string robot_name_{"rm92"};
    double control_rate_hz_{100.0};
    bool spin_enabled_{true};
    double chassis_spin_wz_{3.0};
    double big_yaw_patrol_wz_{-0.6};
    double big_yaw_max_speed_{18.0};
    double big_yaw_phase_kp_{8.0};
    double align_yaw_speed_{10.0};
    double odom_pred_max_dt_{0.04};

    std::vector<double> unfold_pos_, fold_pos_, fold_cmd_pos_;
    double fold_speed_{1.5};
    double stop_lin_vel_tol_{0.05};
    double stop_ang_vel_tol_{0.08};
    double align_error_tol_{0.03};
    double align_vel_tol_{0.25};
    double align_hold_time_{0.05};
    double fold_joint_tol_{0.06};

    double pitch_speed_{10.0};
    double pitch_min_{-0.45};
    double pitch_max_{0.45};
    float last_shoot_speed_{25.0f};
    uint8_t detect_color_{0};
    uint32_t bullet_count_{0};
    double nav_cmd_timeout_{0.5};

    // 状态机与控制内部变量
    FsmState fsm_{FsmState::UP};
    bool want_fold_{false};
    bool seeded_{false};
    bool have_last_sim_s_{false};
    double last_sim_s_{0.0};

    double q0_cmd_{0.0};
    double q0_align_target_{0.0};
    double align_stable_s_{0.0};
    double big_yaw_world_target_{0.0};
    double pitch_target_{0.0};
    double pitch_cmd_{0.0};

    // 下行缓存
    double nav_vx_big_{0.0};
    double nav_vy_big_{0.0};
    double nav_wz_{0.0};
    double last_nav_cmd_wall_s_{-1e9};

    // 传感真值缓存
    bool have_odom_{false};
    double chassis_yaw_unwrapped_{0.0};
    double last_chassis_yaw_wrapped_{0.0};
    double chassis_vx_meas_{0.0};
    double chassis_vy_meas_{0.0};
    double chassis_vz_meas_{0.0};
    double chassis_wz_meas_{0.0};
    double last_odom_sim_s_{0.0};

    bool have_q0_{false};
    double q0_meas_{0.0};
    double q0_vel_meas_{0.0};
    std::array<double, 3> fold_meas_{1.0, 0.0, -1.0};
    std::array<bool, 3> have_fold_meas_{false, false, false};

    bool have_gimbal_imu_{false};
    double gimbal_yaw_{0.0};
    double gimbal_pitch_{0.0};
    double gimbal_roll_{0.0};
    double gimbal_vyaw_{0.0};
    double gimbal_vpitch_{0.0};
    double gimbal_vroll_{0.0};

    // ROS2 通信接口
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr chassis_twist_pub_;
    rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr gimbal_pos_pub_;
    rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr gimbal_yaw_pub_;
    rclcpp::Publisher<std_msgs::msg::Int32>::SharedPtr shooter_fire_pub_;

    rclcpp::Publisher<cs_sim_interfaces::msg::McuBigYawState>::SharedPtr big_yaw_pub_;
    rclcpp::Publisher<cs_sim_interfaces::msg::McuGimbalState>::SharedPtr gimbal_state_pub_;
    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr fold_state_pub_;

    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
    rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_sub_;
    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr gimbal_imu_sub_;

    rclcpp::Subscription<cs_sim_interfaces::msg::McuNavCmd>::SharedPtr mcu_nav_sub_;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr spin_enable_sub_;
    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_sub_;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr fold_sub_;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr plan_fold_sub_;
    rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr pitch_sub_;
    rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr shoot_sub_;

    rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace cs_controller

int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<cs_controller::SimMcuNode>());
    rclcpp::shutdown();
    return 0;
}
