// ===========================================================================
// GimbalDrive：哨兵大 Yaw (0_joint) + 折叠连杆 (1/2/3_joint) 原生 Gazebo 插件
//
// 与 ChassisDrive 共听同一个 /cmd_vel (ignition.msgs.Twist)，零冗余话题：
//   - /cmd_vel.angular.y ：大 Yaw (0_joint) 相对底盘角速度 (rad/s)，0 = 锁定当前角度
//   - /cmd_vel.angular.x ：非零 (|x| > 0.5) 触发大 Yaw 走最短路径回零对齐车头
//   - /fold (Boolean)    ：false=展开 [1,0,-1]，true=折叠 [0,0,0]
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
#include <ignition/msgs/model.pb.h>
#include <ignition/msgs/twist.pb.h>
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

    yawKp_ = _sdf->Get<double>("yaw_kp", 8.0).first;
    yawMaxVel_ = _sdf->Get<double>("yaw_max_vel", 8.0).first;
    yawMaxAcc_ = _sdf->Get<double>("yaw_max_acc", 12.0).first;
    foldKp_ = _sdf->Get<double>("fold_kp", 15.0).first;
    foldMaxVel_ = _sdf->Get<double>("fold_max_vel", 1.5).first;
    cmdTimeout_ = _sdf->Get<double>("cmd_timeout", 0.5).first;
    const double pubHz = _sdf->Get<double>("joint_state_publish_frequency", 100.0).first;
    pubPeriod_ = pubHz > 0 ? 1.0 / pubHz : 0.01;

    const auto yawJoint = _sdf->Get<std::string>("yaw_joint", "chassis_joint").first;
    const auto cmdTopic = _sdf->Get<std::string>("cmd_topic", "/cmd_vel").first;
    const auto foldTopic = _sdf->Get<std::string>("fold_topic", "/fold").first;
    const auto jsTopic = _sdf->Get<std::string>("joint_state_topic", "/joint_states").first;

    jointNames_ = {yawJoint, "1_joint", "2_joint", "3_joint"};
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

    // 被动万向轮关节：若 URDF 存在则一并上报 /joint_states，确保 robot_state_publisher TF 树完整无缺省
    const std::array<std::string, 8> passiveCandidates = {
      "L1_univ_x_joint", "L1_univ_y_joint",
      "L2_univ_x_joint", "L2_univ_y_joint",
      "L3_univ_x_joint", "L3_univ_y_joint",
      "L4_univ_x_joint", "L4_univ_y_joint"
    };
    for (const auto & name : passiveCandidates) {
      const Entity e = model_.JointByName(_ecm, name);
      if (e != kNullEntity) {
        if (!_ecm.Component<components::JointPosition>(e))
          _ecm.CreateComponent(e, components::JointPosition());
        if (!_ecm.Component<components::JointVelocity>(e))
          _ecm.CreateComponent(e, components::JointVelocity());
        passiveJointNames_.push_back(name);
        passiveJoints_.push_back(e);
      }
    }

    node_.Subscribe(cmdTopic, &GimbalDrive::OnCmdVel, this);
    node_.Subscribe(foldTopic, &GimbalDrive::OnFoldCmd, this);
    jsPub_ = node_.Advertise<msgs::Model>(jsTopic);

    ok_ = true;
    ignmsg << "[GimbalDrive] 启动成功: cmd=" << cmdTopic << " fold=" << foldTopic
           << " joint_states=" << jsTopic << " (" << pubHz << " Hz)" << std::endl;
  }

  void PreUpdate(const UpdateInfo & _info, EntityComponentManager & _ecm) override
  {
    if (!ok_ || _info.paused) return;

    const double now = std::chrono::duration<double>(_info.simTime).count();
    const double dt = std::chrono::duration<double>(_info.dt).count();
    if (dt <= 0.0) return;

    double yawVel;
    bool homeReq;
    bool fold;
    {
      std::lock_guard<std::mutex> lk(mtx_);
      if (newCmd_) {
        lastCmdTime_ = now;
        newCmd_ = false;
      }
      yawVel = yawVelCmd_;
      homeReq = homeRequested_;
      homeRequested_ = false;
      fold = fold_;
    }

    if (cmdTimeout_ > 0 && now - lastCmdTime_ > cmdTimeout_) {
      yawVel = 0.0;
    }

    // 1. 大 Yaw (chassis_joint)：angular.x!=0 触发最短路径回零；angular.y 控转速；0 时锁定当前角度防漂移
    const double q0 = readPos(_ecm, joints_[0]);
    if (homeReq) {
      homing_ = true;
      haveHoldTarget_ = false;
    } else if (std::abs(yawVel) > 1e-4) {
      homing_ = false;
      haveHoldTarget_ = false;
    }

    double v0Desired = 0.0;
    if (homing_) {
      const double err = std::atan2(std::sin(-q0), std::cos(-q0));
      v0Desired = std::clamp(yawKp_ * err, -yawMaxVel_, yawMaxVel_);
      if (std::abs(err) < 0.005 && std::abs(yawVelState_) < 0.05) {
        homing_ = false;
        yawHoldTarget_ = q0 + err;
        haveHoldTarget_ = true;
        v0Desired = 0.0;
      }
    } else if (std::abs(yawVel) > 1e-4) {
      v0Desired = std::clamp(yawVel, -yawMaxVel_, yawMaxVel_);
    } else {
      if (!haveHoldTarget_) {
        if (std::abs(yawVelState_) < 0.05) {
          yawHoldTarget_ = q0;
          haveHoldTarget_ = true;
        }
        v0Desired = 0.0;
      } else {
        v0Desired = std::clamp(yawKp_ * (yawHoldTarget_ - q0), -yawMaxVel_, yawMaxVel_);
      }
    }

    // 平滑角加速度限幅，避免大 Yaw 瞬时阶跃冲击云台连杆与 IMU
    const double maxDv = yawMaxAcc_ * dt;
    yawVelState_ += std::clamp(v0Desired - yawVelState_, -maxDv, maxDv);
    setVelCmd(_ecm, joints_[0], yawVelState_);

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
    for (size_t i = 0; i < passiveJoints_.size(); ++i) {
      auto * j = msg.add_joint();
      j->set_name(passiveJointNames_[i]);
      j->mutable_axis1()->set_position(readPos(_ecm, passiveJoints_[i]));
      j->mutable_axis1()->set_velocity(readVel(_ecm, passiveJoints_[i]));
    }

    jsPub_.Publish(msg);
  }

private:
  void OnCmdVel(const msgs::Twist & _msg)
  {
    const double wy = _msg.angular().y();
    const double wx = _msg.angular().x();
    if (!std::isfinite(wy) || !std::isfinite(wx)) return;
    std::lock_guard<std::mutex> lk(mtx_);
    yawVelCmd_ = wy;
    if (std::abs(wx) > 0.5) {
      homeRequested_ = true;
    }
    newCmd_ = true;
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
  std::vector<Entity> passiveJoints_;
  std::vector<std::string> passiveJointNames_;
  std::array<double, 3> unfoldPos_{1.0, 0.0, -1.0};
  std::array<double, 3> foldPos_{0.0, 0.0, 0.0};
  bool ok_{false};

  double yawKp_{8.0}, yawMaxVel_{4.0}, yawMaxAcc_{12.0};
  double foldKp_{15.0}, foldMaxVel_{1.5};
  double cmdTimeout_{0.5};
  double pubPeriod_{0.01}, lastPubTime_{-1e9};

  std::mutex mtx_;
  double yawVelCmd_{0.0};
  bool homeRequested_{false};
  bool newCmd_{false};
  double lastCmdTime_{-1e9};
  bool fold_{false};

  bool homing_{false};
  bool haveHoldTarget_{true};
  double yawHoldTarget_{0.0};
  double yawVelState_{0.0};

  transport::Node node_;
  transport::Node::Publisher jsPub_;
};

}  // namespace cs_gz_plugins

IGNITION_ADD_PLUGIN(cs_gz_plugins::GimbalDrive, ignition::gazebo::System,
                    cs_gz_plugins::GimbalDrive::ISystemConfigure,
                    cs_gz_plugins::GimbalDrive::ISystemPreUpdate,
                    cs_gz_plugins::GimbalDrive::ISystemPostUpdate)
IGNITION_ADD_PLUGIN_ALIAS(cs_gz_plugins::GimbalDrive, "cs_gz_plugins::GimbalDrive")
