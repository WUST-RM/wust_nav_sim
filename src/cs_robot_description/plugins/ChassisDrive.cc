// ===========================================================================
// ChassisDrive：全向底盘速度跟踪插件（Ignition Gazebo Fortress / gz-sim 6）
//
// 订阅 <model>/cmd_vel (ignition.msgs.Twist，车体系 vx vy wz)，每个物理步直接
// 设置模型速度：沿车头水平朝向的 vx、vy 和绕竖直轴的 wz 取指令值，竖直速度和
// roll/pitch 角速度保留物理引擎算出的值，所以重力、落地、上坡仍由物理决定。
//
// 默认参数 = 理想跟踪（发多少跑多少）。实车标定后可以打开下面的限制：
//   <max_linear_vel>   线速度上限 m/s（xy 合速度）      0 = 不限
//   <max_angular_vel>  角速度上限 rad/s                 0 = 不限
//   <max_linear_acc>   线加速度上限 m/s^2（xy 合加速度） 0 = 不限
//   <max_angular_acc>  角加速度上限 rad/s^2             0 = 不限
//   <time_constant>    一阶响应时间常数 s               0 = 无延迟
//   <cmd_timeout>      指令超时 s，超时后目标置零        0 = 一直保持
//   <keep_upright>     防侧翻，默认 true
//   <max_tilt>         倾斜超过这个角度（rad，默认 0.5≈29°）开始把车摆正
//   <upright_gain>     摆正速度 = gain × 倾角（rad/s，上限 4）
//   <odom_publish_frequency> 里程计发布频率 Hz，默认 50
// 处理顺序：限速 -> 一阶滤波 -> 限加速度；开了一阶滤波或限加速度时从实测速度出发（被挡住时推力有上限）。
//
// 发布 <model>/odometry (ignition.msgs.Odometry)：世界系位姿 + 车体系速度，
// 格式与 rmoss MecanumDrive2 一致。
// ===========================================================================
#include <algorithm>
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
#include <ignition/gazebo/components/AngularVelocityCmd.hh>
#include <ignition/gazebo/components/JointPosition.hh>
#include <ignition/gazebo/components/JointVelocity.hh>
#include <ignition/gazebo/components/JointVelocityCmd.hh>
#include <ignition/gazebo/components/LinearVelocity.hh>
#include <ignition/gazebo/components/LinearVelocityCmd.hh>
#include <ignition/gazebo/components/Pose.hh>
#include <ignition/math/Pose3.hh>
#include <ignition/math/Vector3.hh>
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
    const auto name = model_.Name(_ecm);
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
    keepUpright_ = _sdf->Get<bool>("keep_upright", true).first;
    maxTilt_ = _sdf->Get<double>("max_tilt", 0.5).first;
    uprightGain_ = _sdf->Get<double>("upright_gain", 5.0).first;
    const double odomHz = _sdf->Get<double>("odom_publish_frequency", 50.0).first;
    odomPeriod_ = odomHz > 0 ? 1.0 / odomHz : 0.0;

    const auto cmdTopic = _sdf->Get<std::string>("topic", "/cmd_vel").first;
    const auto odomTopic = _sdf->Get<std::string>("odom_topic", "").first;
    const auto yawJointName = _sdf->Get<std::string>("yaw_joint", "").first;
    if (!yawJointName.empty()) {
      yawJoint_ = model_.JointByName(_ecm, yawJointName);
      if (yawJoint_ != kNullEntity) {
        if (!_ecm.Component<components::JointPosition>(yawJoint_))
          _ecm.CreateComponent(yawJoint_, components::JointPosition());
        if (!_ecm.Component<components::JointVelocity>(yawJoint_))
          _ecm.CreateComponent(yawJoint_, components::JointVelocity());
      }
    }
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

    // 3. 读当前位姿和速度，求车头的水平朝向
    const auto * poseC = _ecm.Component<components::WorldPose>(link_);
    const auto * linC = _ecm.Component<components::WorldLinearVelocity>(link_);
    const auto * angC = _ecm.Component<components::WorldAngularVelocity>(link_);
    if (!poseC || !linC || !angC) return;  // 第一步组件还没填
    const auto rotLink = poseC->Data().Rot();
    math::Vector3d fwd = rotLink.RotateVector(math::Vector3d::UnitX);
    if (std::hypot(fwd.X(), fwd.Y()) < 1e-3) fwd = -rotLink.RotateVector(math::Vector3d::UnitZ);  // 车头朝天时退而用车底朝向
    const double heading = std::atan2(fwd.Y(), fwd.X());
    const double ch = std::cos(heading), sh = std::sin(heading);

    // gimbal_link 为大 Yaw 根节点，chassis_joint (axis=-Z) 满足 w_gimbal - w_chassis = dq_joint，
    // 因此施加到根节点的角速度 = w_chassis_cmd + dq_joint_cmd，才能让按 J/L 或 K 时底盘稳稳停在原地、只转大 Yaw
    double dqCmd = 0.0;
    double dqMeas = 0.0;
    if (yawJoint_ != kNullEntity) {
      if (const auto * vc = _ecm.Component<components::JointVelocityCmd>(yawJoint_);
          vc && !vc->Data().empty()) {
        dqCmd = vc->Data()[0];
      }
      if (const auto * vm = _ecm.Component<components::JointVelocity>(yawJoint_);
          vm && !vm->Data().empty()) {
        dqMeas = vm->Data()[0];
      }
    }

    // 4. 从“实测速度”出发做一阶响应和限加速度。被墙/台阶挡住时实测速度≈0，
    //    每步只往前加 a*dt，等效于电机推力有上限；以前从内部积分值出发，挡住了也一直硬推，
    //    物理引擎每步都把车弹回来，IMU 会出现持续上百 g 的加速度。
    const bool limited = tau_ > 0 || maxLinAcc_ > 0 || maxAngAcc_ > 0;
    if (limited) {
      const auto & vw = linC->Data();
      state_.Set(ch * vw.X() + sh * vw.Y(), -sh * vw.X() + ch * vw.Y(), angC->Data().Z() - dqMeas);
    }
    math::Vector3d desired = target;
    if (tau_ > 0) desired = state_ + (target - state_) * std::min(1.0, dt / tau_);
    math::Vector3d dv = desired - state_;
    if (maxLinAcc_ > 0) clampXY(dv, maxLinAcc_ * dt);
    if (maxAngAcc_ > 0) dv.Z() = std::clamp(dv.Z(), -maxAngAcc_ * dt, maxAngAcc_ * dt);
    state_ += dv;

    // 5. 在“水平航向系”里施加指令：vx/vy 沿大 Yaw (gimbal_link) 水平面，wWorld.Z = w_chassis + dq_joint。
    math::Vector3d vWorld = linC->Data();
    math::Vector3d wWorld = angC->Data();
    vWorld.X() = ch * state_.X() - sh * state_.Y();
    vWorld.Y() = sh * state_.X() + ch * state_.Y();
    wWorld.Z() = state_.Z() + dqCmd;

    // 6. 防侧翻：倾斜超过 max_tilt 后，给一个把车摆正的 roll/pitch 角速度，摆到 2° 以内再交还物理。
    //    max_tilt 以下完全不管，斜坡、颠簸照常。真车重心低、不会被这点碰撞顶翻，仿真里用这个兜底。
    if (keepUpright_) {
      const math::Vector3d up = rotLink.RotateVector(math::Vector3d::UnitZ);
      const double tilt = std::acos(std::clamp(up.Z(), -1.0, 1.0));
      if (tilt > maxTilt_) righting_ = true;
      if (tilt < 0.035) righting_ = false;
      if (righting_) {
        math::Vector3d axis = up.Cross(math::Vector3d::UnitZ);  // 把 up 转回 +z 的旋转轴
        if (axis.Length() < 1e-6) axis = math::Vector3d::UnitX;  // 完全倒扣
        axis.Normalize();
        const double rate = std::min(uprightGain_ * tilt, 4.0);
        wWorld.X() = axis.X() * rate;
        wWorld.Y() = axis.Y() * rate;
      }
    }

    // 7. 速度指令是模型坐标系下的，换算一次（base_link 与模型系不重合时也正确）
    const auto rotModel = worldPose(model_.Entity(), _ecm).Rot();
    const auto vCmd = rotModel.RotateVectorReverse(vWorld);
    const auto wCmd = rotModel.RotateVectorReverse(wWorld);
    setCmd<components::LinearVelocityCmd>(_ecm, vCmd);
    setCmd<components::AngularVelocityCmd>(_ecm, wCmd);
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

  template <typename Comp>
  void setCmd(EntityComponentManager & _ecm, const math::Vector3d & v)
  {
    const auto e = model_.Entity();
    if (_ecm.Component<Comp>(e)) {
      _ecm.SetComponentData<Comp>(e, v);
    } else {
      _ecm.CreateComponent(e, Comp(v));
    }
  }

  Model model_{kNullEntity};
  Entity link_{kNullEntity};
  Entity yawJoint_{kNullEntity};
  bool ok_{false};
  bool publishOdom_{false};

  double maxLinVel_{0}, maxAngVel_{0}, maxLinAcc_{0}, maxAngAcc_{0};
  double tau_{0}, cmdTimeout_{0.5}, odomPeriod_{0.02};
  bool keepUpright_{true};
  double maxTilt_{0.5}, uprightGain_{5.0};
  bool righting_{false};

  transport::Node node_;
  transport::Node::Publisher odomPub_;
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
