// 四轮 X 型全向底盘。只向轮关节施加力矩，牵引力由球面接触提供。
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <memory>
#include <mutex>
#include <string>

#include <ignition/common/Util.hh>
#include <ignition/gazebo/Conversions.hh>
#include <ignition/gazebo/Model.hh>
#include <ignition/gazebo/System.hh>
#include <ignition/gazebo/Util.hh>
#include <ignition/gazebo/components/AngularVelocity.hh>
#include <ignition/gazebo/components/JointForceCmd.hh>
#include <ignition/gazebo/components/JointPosition.hh>
#include <ignition/gazebo/components/JointVelocity.hh>
#include <ignition/gazebo/components/LinearVelocity.hh>
#include <ignition/gazebo/components/Pose.hh>
#include <ignition/math/Pose3.hh>
#include <ignition/math/Vector3.hh>
#include <ignition/msgs/model.pb.h>
#include <ignition/msgs/odometry.pb.h>
#include <ignition/msgs/twist.pb.h>
#include <ignition/plugin/Register.hh>
#include <ignition/transport/Node.hh>

namespace cs_gz_plugins
{
using namespace ignition;
using namespace ignition::gazebo;

class ChassisDrive : public System,
                     public ISystemConfigure,
                     public ISystemPreUpdate,
                     public ISystemPostUpdate
{
public:
  void Configure(const Entity & _entity, const std::shared_ptr<const sdf::Element> & _sdf,
                 EntityComponentManager & _ecm, EventManager &) override
  {
    model_ = Model(_entity);
    if (!model_.Valid(_ecm)) {
      ignerr << "[ChassisDrive] 必须挂在 model 上" << std::endl;
      return;
    }
    const auto linkName = _sdf->Get<std::string>("chassis_link", "base_link").first;
    link_ = model_.LinkByName(_ecm, linkName);
    if (link_ == kNullEntity) {
      ignerr << "[ChassisDrive] 找不到 chassis_link [" << linkName << "]" << std::endl;
      return;
    }
    maxLinVel_ = _sdf->Get<double>("max_linear_vel", 0.0).first;
    maxAngVel_ = _sdf->Get<double>("max_angular_vel", 0.0).first;
    maxLinAcc_ = _sdf->Get<double>("max_linear_acc", 0.0).first;
    maxAngAcc_ = _sdf->Get<double>("max_angular_acc", 0.0).first;
    tau_ = _sdf->Get<double>("time_constant", 0.0).first;
    cmdTimeout_ = _sdf->Get<double>("cmd_timeout", 0.5).first;
    radius_ = _sdf->Get<double>("wheel_radius", 0.0).first;
    arm_ = _sdf->Get<double>("wheel_arm", 0.0).first;
    maxSpeed_ = _sdf->Get<double>("wheel_max_speed", 0.0).first;
    maxTorque_ = _sdf->Get<double>("wheel_max_torque", 0.0).first;
    kp_ = _sdf->Get<double>("wheel_kp", 6.0).first;
    ki_ = _sdf->Get<double>("wheel_ki", 12.0).first;
    kd_ = _sdf->Get<double>("wheel_kd", 0.0).first;
    if (!(radius_ > 0 && arm_ > 0 && maxSpeed_ > 0 && maxTorque_ > 0 &&
          kp_ >= 0 && ki_ >= 0 && kd_ >= 0)) {
      ignerr << "[ChassisDrive] 轮子几何、限幅或 PID 参数无效" << std::endl;
      return;
    }
    const double odomHz = _sdf->Get<double>("odom_publish_frequency", 50.0).first;
    odomPeriod_ = odomHz > 0 ? 1.0 / odomHz : 0.0;

    const auto cmdTopic = _sdf->Get<std::string>("topic", "/cmd_vel").first;
    const auto odomTopic = _sdf->Get<std::string>("odom_topic", "").first;
    const auto yawJointName = _sdf->Get<std::string>("yaw_joint", "").first;
    yawJoint_ = model_.JointByName(_ecm, yawJointName);
    if (yawJoint_ == kNullEntity) {
      ignerr << "[ChassisDrive] 找不到 " << yawJointName << std::endl;
      return;
    }
    if (!_ecm.Component<components::JointPosition>(yawJoint_))
      _ecm.CreateComponent(yawJoint_, components::JointPosition());
    for (size_t i = 0; i < wheels_.size(); ++i) {
      const auto jointName = "L" + std::to_string(i + 1) + "_JOINT";
      auto & joint = wheels_[i].joint;
      joint = model_.JointByName(_ecm, jointName);
      if (joint == kNullEntity) {
        ignerr << "[ChassisDrive] 找不到 " << jointName << std::endl;
        return;
      }
      if (!_ecm.Component<components::JointVelocity>(joint))
        _ecm.CreateComponent(joint, components::JointVelocity());
    }
    wheelPub_ = node_.Advertise<msgs::Model>("/wheel_commands");
    node_.Subscribe(cmdTopic, &ChassisDrive::OnCmd, this);
    if (!odomTopic.empty() && odomHz > 0) {
      odomPub_ = node_.Advertise<msgs::Odometry>(odomTopic);
      publishOdom_ = true;
    }
    odomFrame_ = _sdf->Get<std::string>("odom_frame", "odom").first;
    childFrame_ = _sdf->Get<std::string>("child_frame", common::replaceAll(linkName, "::", "/")).first;

    // 物理系统只给已存在的组件填值，这里先创建
    if (!_ecm.Component<components::WorldPose>(link_))
      _ecm.CreateComponent(link_, components::WorldPose());
    if (!_ecm.Component<components::WorldLinearVelocity>(link_))
      _ecm.CreateComponent(link_, components::WorldLinearVelocity());
    if (!_ecm.Component<components::WorldAngularVelocity>(link_))
      _ecm.CreateComponent(link_, components::WorldAngularVelocity());

    ignmsg << "[ChassisDrive] cmd=[" << cmdTopic << "] odom=[" << odomTopic << "]"
           << " max_v=" << maxLinVel_ << " max_w=" << maxAngVel_
           << " max_a=" << maxLinAcc_ << " max_aw=" << maxAngAcc_
           << " tau=" << tau_ << " timeout=" << cmdTimeout_ << std::endl;
    ok_ = true;
  }

  void PreUpdate(const UpdateInfo & _info, EntityComponentManager & _ecm) override
  {
    if (!ok_ || _info.paused) return;
    const double dt = std::chrono::duration<double>(_info.dt).count();
    const double now = std::chrono::duration<double>(_info.simTime).count();
    if (dt <= 0) return;

    // 1. 取指令；超时则目标置零
    math::Vector3d target;  // (vx, vy, wz)
    {
      std::lock_guard<std::mutex> lk(mtx_);
      if (newCmd_) { lastCmdTime_ = now; newCmd_ = false; }
      target = cmd_;
    }
    if (cmdTimeout_ > 0 && now - lastCmdTime_ > cmdTimeout_) target = math::Vector3d::Zero;

    // 2. 限速
    clampXY(target, maxLinVel_);
    if (maxAngVel_ > 0) target.Z() = std::clamp(target.Z(), -maxAngVel_, maxAngVel_);

    // 只平滑指令。车体的实际加速度由电机力矩、负载和接触决定。
    auto delta = target - state_;
    if (tau_ > 0) delta *= std::min(1.0, dt / tau_);
    clampXY(delta, maxLinAcc_ * dt);
    if (maxAngAcc_ > 0)
      delta.Z() = std::clamp(delta.Z(), -maxAngAcc_ * dt, maxAngAcc_ * dt);
    state_ += delta;

    // chassis_joint 轴为 -Z，q 是大 Yaw 相对底盘的朝向。
    const auto * yaw = _ecm.Component<components::JointPosition>(yawJoint_);
    if (!yaw || yaw->Data().empty()) return;
    const double q = yaw->Data()[0];
    const double c = std::cos(q), s = std::sin(q);
    const double x = (c * state_.X() - s * state_.Y()) / std::sqrt(2.0);
    const double y = (s * state_.X() + c * state_.Y()) / std::sqrt(2.0);
    const double turn = arm_ * state_.Z();
    // L1 左后、L2 左前、L3 右前、L4 右后。正转的牵引方向均为逆时针切向。
    const std::array<double, 4> speeds = {
      -x - y + turn, -x + y + turn, x + y + turn, x - y + turn
    };
    double peak = maxSpeed_ * radius_;
    for (double v : speeds) peak = std::max(peak, std::abs(v));
    const bool publish = wheelPub_.HasConnections() && now - lastWheelTime_ >= 0.01 - 1e-9;
    msgs::Model commands;
    // 同比例限速，避免组合运动饱和时改变方向和曲率。
    for (size_t i = 0; i < wheels_.size(); ++i) {
      auto & wheel = wheels_[i];
      const auto * vel = _ecm.Component<components::JointVelocity>(wheel.joint);
      if (!vel || vel->Data().empty()) continue;
      const double goal = speeds[i] * maxSpeed_ / peak;
      const double torque = wheelTorque(wheel, goal, vel->Data()[0], dt);
      _ecm.SetComponentData<components::JointForceCmd>(wheel.joint, {torque});
      if (publish) {
        auto * joint = commands.add_joint();
        joint->set_name("L" + std::to_string(i + 1) + "_JOINT");
        joint->mutable_axis1()->set_velocity(goal);
        joint->mutable_axis1()->set_force(torque);
      }
    }
    if (publish && commands.joint_size() == 4) {
      commands.set_name(model_.Name(_ecm));
      commands.mutable_header()->mutable_stamp()->CopyFrom(convert<msgs::Time>(_info.simTime));
      wheelPub_.Publish(commands);
      lastWheelTime_ = now;
    }
  }

  void PostUpdate(const UpdateInfo & _info, const EntityComponentManager & _ecm) override
  {
    if (!ok_ || !publishOdom_ || _info.paused) return;
    const double now = std::chrono::duration<double>(_info.simTime).count();
    if (odomPeriod_ > 0 && now - lastOdomTime_ < odomPeriod_) return;
    const auto * poseC = _ecm.Component<components::WorldPose>(link_);
    const auto * linC = _ecm.Component<components::WorldLinearVelocity>(link_);
    const auto * angC = _ecm.Component<components::WorldAngularVelocity>(link_);
    if (!poseC || !linC || !angC) return;
    lastOdomTime_ = now;

    const auto & pose = poseC->Data();
    const auto vBody = pose.Rot().RotateVectorReverse(linC->Data());
    const auto wBody = pose.Rot().RotateVectorReverse(angC->Data());

    msgs::Odometry msg;
    msg.mutable_header()->mutable_stamp()->CopyFrom(convert<msgs::Time>(_info.simTime));
    auto * f = msg.mutable_header()->add_data();
    f->set_key("frame_id");
    f->add_value(odomFrame_);
    auto * c = msg.mutable_header()->add_data();
    c->set_key("child_frame_id");
    c->add_value(childFrame_);
    msgs::Set(msg.mutable_pose(), pose);
    msgs::Set(msg.mutable_twist()->mutable_linear(), vBody);
    msgs::Set(msg.mutable_twist()->mutable_angular(), wBody);
    odomPub_.Publish(msg);
  }

private:
  void OnCmd(const msgs::Twist & _msg)
  {
    if (!std::isfinite(_msg.linear().x()) || !std::isfinite(_msg.linear().y()) ||
        !std::isfinite(_msg.angular().z())) return;
    std::lock_guard<std::mutex> lk(mtx_);
    cmd_.Set(_msg.linear().x(), _msg.linear().y(), _msg.angular().z());
    newCmd_ = true;
  }

  // 限制 (x, y) 合向量长度，z 不动
  static void clampXY(math::Vector3d & v, double maxNorm)
  {
    if (maxNorm <= 0) return;
    const double n = std::hypot(v.X(), v.Y());
    if (n > maxNorm) {
      v.X() *= maxNorm / n;
      v.Y() *= maxNorm / n;
    }
  }

  struct Wheel {
    Entity joint{kNullEntity};
    double integral{0.0};
    double lastSpeed{0.0};
    double lastGoal{0.0};
  };

  double wheelTorque(Wheel & wheel, double goal, double measured, double dt) const
  {
    // 对实测轮速微分以免目标跳变产生尖峰。饱和时只允许积分向解饱和方向变化。
    const double error = goal - measured;
    const double pd = kp_ * error - kd_ * (measured - wheel.lastSpeed) / dt;
    wheel.lastSpeed = measured;
    // 变速段主要靠比例项跟踪，避免把加减速时的惯性误差积成停车后的反向力矩。
    const bool steady = std::abs(goal - wheel.lastGoal) < 1e-6;
    wheel.lastGoal = goal;
    const double candidate = std::clamp(wheel.integral + ki_ * error * dt,
                                        -maxTorque_, maxTorque_);
    if (steady && (pd + candidate <= maxTorque_ || error < 0) &&
        (pd + candidate >= -maxTorque_ || error > 0))
      wheel.integral = candidate;
    return std::clamp(pd + wheel.integral, -maxTorque_, maxTorque_);
  }

  std::array<Wheel, 4> wheels_;
  double radius_{}, arm_{}, maxTorque_{}, maxSpeed_{};
  double kp_{}, ki_{}, kd_{};

  Model model_{kNullEntity};
  Entity link_{kNullEntity};
  Entity yawJoint_{kNullEntity};
  bool ok_{false};
  bool publishOdom_{false};

  double maxLinVel_{0}, maxAngVel_{0}, maxLinAcc_{0}, maxAngAcc_{0};
  double tau_{0}, cmdTimeout_{0.5}, odomPeriod_{0.02};
  transport::Node node_;
  transport::Node::Publisher odomPub_, wheelPub_;
  double lastWheelTime_{-1e9};
  std::string odomFrame_, childFrame_;

  std::mutex mtx_;
  math::Vector3d cmd_;
  bool newCmd_{false};
  double lastCmdTime_{0};
  double lastOdomTime_{-1e9};
  math::Vector3d state_;  // 当前跟踪的 (vx, vy, wz)
};

}  // namespace cs_gz_plugins

IGNITION_ADD_PLUGIN(cs_gz_plugins::ChassisDrive, ignition::gazebo::System,
                    cs_gz_plugins::ChassisDrive::ISystemConfigure,
                    cs_gz_plugins::ChassisDrive::ISystemPreUpdate,
                    cs_gz_plugins::ChassisDrive::ISystemPostUpdate)
IGNITION_ADD_PLUGIN_ALIAS(cs_gz_plugins::ChassisDrive, "cs_gz_plugins::ChassisDrive")
