// ===========================================================================
// 简易底盘 + 云台折叠 + 瞄准(Yaw/Pitch) + 发弹 控制节点（兼容备用，零 rmoss 依赖）
// 默认比赛仿真推荐启用 sim_mcu_node（mcu_sim:=true）；mcu_sim:=false 时回退到本节点。
//
// 控制接口：
//   - 服务 chassis_cmd (cs_sim_interfaces/srv/ChassisCmd): vx, vy, w, fold
//   - 话题 cmd_vel (geometry_msgs/Twist): linear.x, linear.y, angular.z
//   - 话题 fold (std_msgs/Bool): 云台折叠/展开 (1/2/3_joint)
//   - 话题 gimbal_yaw (std_msgs/Float64): 相对车头大 yaw (rad)
//   - 话题 gimbal_pitch (std_msgs/Float64): 相对俯仰角 (rad, 抬头负/低头正，叠加在 3_joint 上)
//   - 话题 shoot (std_msgs/Int32): 快捷发弹数量
// ===========================================================================
#include <algorithm>
#include <chrono>
#include <cmath>
#include <string>
#include <vector>

#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/float64.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <std_msgs/msg/int32.hpp>

#include "cs_sim_interfaces/srv/chassis_cmd.hpp"

using namespace std::chrono_literals;

namespace cs_controller {

class ControllerJoint : public rclcpp::Node {
public:
    explicit ControllerJoint(const rclcpp::NodeOptions & options = rclcpp::NodeOptions())
    : Node("controller_joint", options)
    {
        robot_name_ = declare_parameter<std::string>("robot_name", "rm92");
        unfold_pos_ = declare_parameter<std::vector<double>>("unfold_positions", {1.0, 0.0, -1.0});
        fold_pos_   = declare_parameter<std::vector<double>>("fold_positions",   {0.0, 0.0, 0.0});
        fold_speed_ = declare_parameter<double>("fold_speed", 1.5);
        yaw_speed_  = declare_parameter<double>("gimbal_yaw_speed", 12.0);
        pitch_speed_ = declare_parameter<double>("gimbal_pitch_speed", 10.0);
        pitch_min_  = declare_parameter<double>("gimbal_pitch_min", -0.45);
        pitch_max_  = declare_parameter<double>("gimbal_pitch_max",  0.45);
        const auto twist_topic = declare_parameter<std::string>(
            "chassis_cmd_vel_topic", "/" + robot_name_ + "/cmd_vel");
        const auto frame = declare_parameter<std::string>("velocity_frame", "gimbal");
        if (frame != "gimbal" && frame != "chassis") {
            throw std::invalid_argument("velocity_frame 只能是 gimbal 或 chassis");
        }
        gimbal_frame_ = frame == "gimbal";

        if (unfold_pos_.size() != 3 || fold_pos_.size() != 3) {
            throw std::invalid_argument(
                "unfold_positions / fold_positions 必须是 3 个值 [1_joint, 2_joint, 3_joint]");
        }
        current_pos_ = unfold_pos_;

        twist_pub_  = create_publisher<geometry_msgs::msg::Twist>(twist_topic, 10);
        gimbal_pub_ = create_publisher<std_msgs::msg::Float64MultiArray>(
            "/gimbal_position_controller/commands", 10);
        yaw_pub_ = create_publisher<std_msgs::msg::Float64MultiArray>(
            "/gimbal_yaw_controller/commands", 10);
        shooter_fire_pub_ = create_publisher<std_msgs::msg::Int32>(
            "/" + robot_name_ + "/small_shooter/shoot", 10);

        chassis_srv_ = create_service<cs_sim_interfaces::srv::ChassisCmd>(
            "chassis_cmd",
            [this](const cs_sim_interfaces::srv::ChassisCmd::Request::SharedPtr req,
                   cs_sim_interfaces::srv::ChassisCmd::Response::SharedPtr res) {
                twist_.linear.x  = req->vx;
                twist_.linear.y  = req->vy;
                twist_.angular.z = req->w;
                setFold(req->fold);
                res->success = true;
            });

        cmd_sub_ = create_subscription<geometry_msgs::msg::Twist>(
            "cmd_vel", 10, [this](const geometry_msgs::msg::Twist::SharedPtr m) {
                twist_ = geometry_msgs::msg::Twist();
                twist_.linear.x  = m->linear.x;
                twist_.linear.y  = m->linear.y;
                twist_.angular.z = m->angular.z;
            });
        fold_sub_ = create_subscription<std_msgs::msg::Bool>(
            "fold", 10, [this](const std_msgs::msg::Bool::SharedPtr m) { setFold(m->data); });
        joint_sub_ = create_subscription<sensor_msgs::msg::JointState>(
            "/joint_states", rclcpp::SensorDataQoS(),
            [this](const sensor_msgs::msg::JointState::SharedPtr m) {
                for (size_t i = 0; i < m->name.size() && i < m->position.size(); ++i) {
                    if (m->name[i] == "0_joint") {
                        yaw_meas_ = m->position[i];
                        have_yaw_meas_ = true;
                    }
                }
            });
        yaw_sub_ = create_subscription<std_msgs::msg::Float64>(
            "gimbal_yaw", 10, [this](const std_msgs::msg::Float64::SharedPtr m) {
                if (std::isfinite(m->data)) {
                    yaw_rel_target_ = m->data;
                }
            });
        pitch_sub_ = create_subscription<std_msgs::msg::Float64>(
            "gimbal_pitch", 10, [this](const std_msgs::msg::Float64::SharedPtr m) {
                if (std::isfinite(m->data)) {
                    pitch_target_ = std::clamp(m->data, pitch_min_, pitch_max_);
                }
            });
        shoot_simple_sub_ = create_subscription<std_msgs::msg::Int32>(
            "shoot", 10, [this](const std_msgs::msg::Int32::SharedPtr m) {
                if (m->data > 0) {
                    shooter_fire_pub_->publish(*m);
                }
            });

        last_tick_ = now_s();
        timer_ = create_wall_timer(10ms, [this]() { tick(); });
        RCLCPP_INFO(
            get_logger(),
            "ControllerJoint 启动 (robot=%s, 速度系=%s)",
            robot_name_.c_str(),
            gimbal_frame_ ? "炮管 (gimbal)" : "车体 (chassis)");
    }

private:
    void setFold(bool f)
    {
        if (f != fold_) RCLCPP_INFO(get_logger(), "云台%s", f ? "折叠" : "展开");
        fold_ = f;
    }

    static double now_s()
    {
        return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
    }

    void tick()
    {
        const double t = now_s();
        const double dt = std::clamp(t - last_tick_, 0.0, 0.1);
        last_tick_ = t;

        // 1. 折叠基座插值 [1_joint, 2_joint, 3_joint]
        const double fold_step = fold_speed_ * dt;
        const auto & fold_target = fold_ ? fold_pos_ : unfold_pos_;
        for (size_t i = 0; i < current_pos_.size(); ++i) {
            const double err = fold_target[i] - current_pos_[i];
            current_pos_[i] += std::clamp(err, -fold_step, fold_step);
        }

        // 2. 云台 Pitch 插值（叠加在 3_joint 上；折叠态自动归零保护）
        const double pitch_goal = fold_ ? 0.0 : std::clamp(pitch_target_, pitch_min_, pitch_max_);
        const double pitch_step = pitch_speed_ * dt;
        pitch_ += std::clamp(pitch_goal - pitch_, -pitch_step, pitch_step);

        std_msgs::msg::Float64MultiArray g;
        g.data = {
            current_pos_[0],
            current_pos_[1],
            std::clamp(current_pos_[2] + pitch_, -M_PI, M_PI)
        };
        gimbal_pub_->publish(g);

        // 3. 大 Yaw 控制（0_joint）
        const double yaw_step = yaw_speed_ * dt;
        yaw_ += std::clamp(yaw_rel_target_ - yaw_, -yaw_step, yaw_step);

        std_msgs::msg::Float64MultiArray y;
        y.data = {yaw_};
        yaw_pub_->publish(y);

        // 4. 底盘速度输出（炮管系 -> 车体系旋转）
        geometry_msgs::msg::Twist out = twist_;
        if (gimbal_frame_) {
            const double q = have_yaw_meas_ ? yaw_meas_ : yaw_;
            const double c = std::cos(q), sn = std::sin(q);
            out.linear.x = c * twist_.linear.x - sn * twist_.linear.y;
            out.linear.y = sn * twist_.linear.x + c * twist_.linear.y;
        }
        twist_pub_->publish(out);
    }

    std::string robot_name_{"rm92"};
    std::vector<double> unfold_pos_, fold_pos_, current_pos_;
    double fold_speed_{1.5};
    double yaw_speed_{12.0};
    double pitch_speed_{10.0};
    double pitch_min_{-0.45};
    double pitch_max_{0.45};
    double yaw_{0.0}, yaw_rel_target_{0.0};
    double pitch_{0.0}, pitch_target_{0.0};

    bool gimbal_frame_{true};
    double yaw_meas_{0.0};
    bool have_yaw_meas_{false};
    bool fold_{false};
    double last_tick_{0.0};
    geometry_msgs::msg::Twist twist_;

    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr twist_pub_;
    rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr gimbal_pub_;
    rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr yaw_pub_;
    rclcpp::Publisher<std_msgs::msg::Int32>::SharedPtr shooter_fire_pub_;

    rclcpp::Service<cs_sim_interfaces::srv::ChassisCmd>::SharedPtr chassis_srv_;
    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_sub_;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr fold_sub_;
    rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr yaw_sub_;
    rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr pitch_sub_;
    rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr shoot_simple_sub_;
    rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_sub_;
    rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace cs_controller

int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<cs_controller::ControllerJoint>());
    rclcpp::shutdown();
    return 0;
}
