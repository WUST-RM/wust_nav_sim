// ===========================================================================
// GimbalDrive：哨兵大 Yaw (0_joint) + 折叠连杆 (1/2/3_joint) 原生 Gazebo 插件
//
// 替代 gz_ros2_control，彻底消除 controller_manager / transition_event /
// dynamic_joint_states 等冗余话题与启动等待：
//   - 订阅 /gimbal_yaw (ignition.msgs.Double)：大 Yaw 目标角 (rad)，自动走最短路径 (wrapPi)
//   - 订阅 /fold       (ignition.msgs.Boolean)：false=展开 [1,0,-1]，true=折叠 [0,0,0]
//   - 发布 /joint_states (ignition.msgs.Model, 100 Hz)：驱动 robot_state_publisher 广播全局 TF
// ===========================================================================
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include <ignition/gazebo/Conversions.hh>
#include <ignition/gazebo/Model.hh>
#include <ignition/gazebo/System.hh>
#include <ignition/gazebo/components/JointPosition.hh>
#include <ignition/gazebo/components/JointPositionReset.hh>
#include <ignition/gazebo/components/JointVelocity.hh>
#include <ignition/gazebo/components/JointVelocityCmd.hh>
#include <ignition/msgs/boolean.pb.h>
#include <ignition/msgs/double.pb.h>
#include <ignition/msgs/model.pb.h>
#include <ignition/plugin/Register.hh>
#include <ignition/transport/Node.hh>

namespace cs_gz_plugins
{
using namespace ignition;
using namespace ignition::gazebo;

class GimbalDrive : public System,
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
      ignerr << "[GimbalDrive] 必须挂在 model 上" << std::endl;
      return;
    }

    yawKp_ = _sdf->Get<double>("yaw_kp", 15.0).first;
    yawMaxVel_ = _sdf->Get<double>("yaw_max_vel", 8.0).first;
    foldKp_ = _sdf->Get<double>("fold_kp", 15.0).first;
    foldMaxVel_ = _sdf->Get<double>("fold_max_vel", 1.5).first;
    const double pubHz = _sdf->Get<double>("joint_state_publish_frequency", 100.0).first;
    pubPeriod_ = pubHz > 0 ? 1.0 / pubHz : 0.01;

    const auto yawTopic = _sdf->Get<std::string>("yaw_topic", "/gimbal_yaw").first;
    const auto foldTopic = _sdf->Get<std::string>("fold_topic", "/fold").first;
    const auto jsTopic = _sdf->Get<std::string>("joint_state_topic", "/joint_states").first;

    jointNames_ = {"0_joint", "1_joint", "2_joint", "3_joint"};
    unfoldPos_ = {1.0, 0.0, -1.0};
    foldPos_ = {0.0, 0.0, 0.0};

    for (size_t i = 0; i < 4; ++i) {
      joints_[i] = model_.JointByName(_ecm, jointNames_[i]);
      if (joints_[i] == kNullEntity) {
        ignerr << "[GimbalDrive] 找不到关节 [" << jointNames_[i] << "]" << std::endl;
        return;
      }
      if (!_ecm.Component<components::JointPosition>(joints_[i]))
        _ecm.CreateComponent(joints_[i], components::JointPosition());
      if (!_ecm.Component<components::JointVelocity>(joints_[i]))
        _ecm.CreateComponent(joints_[i], components::JointVelocity());
    }

    // 出生默认展开态：[0_joint=0, 1_joint=1.0, 2_joint=0.0, 3_joint=-1.0]
    const std::array<double, 4> initPos = {0.0, unfoldPos_[0], unfoldPos_[1], unfoldPos_[2]};
    for (size_t i = 0; i < 4; ++i) {
      _ecm.SetComponentData<components::JointPositionReset>(joints_[i], {initPos[i]});
    }

    node_.Subscribe(yawTopic, &GimbalDrive::OnYawCmd, this);
    node_.Subscribe(foldTopic, &GimbalDrive::OnFoldCmd, this);
    jsPub_ = node_.Advertise<msgs::Model>(jsTopic);

    ok_ = true;
    ignmsg << "[GimbalDrive] 启动成功: yaw=" << yawTopic << " fold=" << foldTopic
           << " joint_states=" << jsTopic << " (" << pubHz << " Hz)" << std::endl;
  }

  void PreUpdate(const UpdateInfo & _info, EntityComponentManager & _ecm) override
  {
    if (!ok_ || _info.paused) return;

    double yawTarget;
    bool fold;
    {
      std::lock_guard<std::mutex> lk(mtx_);
      yawTarget = yawTarget_;
      fold = fold_;
    }

    // 1. 大 Yaw (0_joint)：连续旋转，始终按最短角度路径 (-pi, pi] 跟踪目标角
    const double q0 = readPos(_ecm, joints_[0]);
    const double yawErr = std::atan2(std::sin(yawTarget - q0), std::cos(yawTarget - q0));
    const double v0 = std::clamp(yawKp_ * yawErr, -yawMaxVel_, yawMaxVel_);
    setVelCmd(_ecm, joints_[0], v0);

    // 2. 折叠机构 (1_joint, 2_joint, 3_joint)
    const auto & targetFold = fold ? foldPos_ : unfoldPos_;
    for (size_t i = 0; i < 3; ++i) {
      const double q = readPos(_ecm, joints_[i + 1]);
      const double err = targetFold[i] - q;
      const double v = std::clamp(foldKp_ * err, -foldMaxVel_, foldMaxVel_);
      setVelCmd(_ecm, joints_[i + 1], v);
    }
  }

  void PostUpdate(const UpdateInfo & _info, const EntityComponentManager & _ecm) override
  {
    if (!ok_ || _info.paused) return;

    const double now = std::chrono::duration<double>(_info.simTime).count();
    if (now - lastPubTime_ + 1e-9 < pubPeriod_) return;
    lastPubTime_ = now;

    msgs::Model msg;
    msg.mutable_header()->mutable_stamp()->CopyFrom(convert<msgs::Time>(_info.simTime));
    msg.set_name(model_.Name(_ecm));

    for (size_t i = 0; i < 4; ++i) {
      auto * j = msg.add_joint();
      j->set_name(jointNames_[i]);
      j->mutable_axis1()->set_position(readPos(_ecm, joints_[i]));
      j->mutable_axis1()->set_velocity(readVel(_ecm, joints_[i]));
    }

    jsPub_.Publish(msg);
  }

private:
  void OnYawCmd(const msgs::Double & _msg)
  {
    if (!std::isfinite(_msg.data())) return;
    std::lock_guard<std::mutex> lk(mtx_);
    yawTarget_ = _msg.data();
  }

  void OnFoldCmd(const msgs::Boolean & _msg)
  {
    std::lock_guard<std::mutex> lk(mtx_);
    fold_ = _msg.data();
  }

  static double readPos(const EntityComponentManager & _ecm, Entity _joint)
  {
    const auto * c = _ecm.Component<components::JointPosition>(_joint);
    return (c && !c->Data().empty()) ? c->Data()[0] : 0.0;
  }

  static double readVel(const EntityComponentManager & _ecm, Entity _joint)
  {
    const auto * c = _ecm.Component<components::JointVelocity>(_joint);
    return (c && !c->Data().empty()) ? c->Data()[0] : 0.0;
  }

  static void setVelCmd(EntityComponentManager & _ecm, Entity _joint, double _vel)
  {
    auto * c = _ecm.Component<components::JointVelocityCmd>(_joint);
    if (c) {
      c->Data() = {_vel};
    } else {
      _ecm.CreateComponent(_joint, components::JointVelocityCmd({_vel}));
    }
  }

  Model model_{kNullEntity};
  std::array<Entity, 4> joints_{kNullEntity, kNullEntity, kNullEntity, kNullEntity};
  std::array<std::string, 4> jointNames_;
  std::array<double, 3> unfoldPos_{1.0, 0.0, -1.0};
  std::array<double, 3> foldPos_{0.0, 0.0, 0.0};
  bool ok_{false};

  double yawKp_{15.0}, yawMaxVel_{8.0};
  double foldKp_{15.0}, foldMaxVel_{1.5};
  double pubPeriod_{0.01}, lastPubTime_{-1e9};

  std::mutex mtx_;
  double yawTarget_{0.0};
  bool fold_{false};

  transport::Node node_;
  transport::Node::Publisher jsPub_;
};

}  // namespace cs_gz_plugins

IGNITION_ADD_PLUGIN(cs_gz_plugins::GimbalDrive, ignition::gazebo::System,
                    cs_gz_plugins::GimbalDrive::ISystemConfigure,
                    cs_gz_plugins::GimbalDrive::ISystemPreUpdate,
                    cs_gz_plugins::GimbalDrive::ISystemPostUpdate)
IGNITION_ADD_PLUGIN_ALIAS(cs_gz_plugins::GimbalDrive, "cs_gz_plugins::GimbalDrive")
