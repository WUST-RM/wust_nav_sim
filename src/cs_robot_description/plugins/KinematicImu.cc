// ===========================================================================
// KinematicImu：按刚体运动学算出来的 IMU（Ignition Gazebo Fortress / gz-sim 6）
//
// 为什么不用 Gazebo 自带的 imu 传感器：底盘由 ChassisDrive 直接设置速度（VelocityCmd），
// 物理引擎给出的连杆加速度和车实际的运动对不上（实测：车画弧线时 IMU 的比力和真值
// 二阶差分差 0.5~6 m/s²），LIO 用了这种 IMU 会在转弯后跑飞。
//
// 这里每个物理步读连杆的世界位姿和速度，算 IMU 安装点的速度 v_p = v + ω × (R·r)，
// 每个发布周期用“周期首尾速度差 / 周期”得到平均加速度（不需要数值二阶差分，没有噪声放大），
//   比力 f = R_imuᵀ (a + g·ẑ)，角速度 ω_imu = R_imuᵀ ω
// 时间戳取周期中点。发布 ignition.msgs.IMU，单位 m/s²、rad/s（和 Gazebo imu 传感器一致）。
//
// SDF 参数：
//   <link>          连杆名，默认 base_link
//   <imu_pose>      IMU 在连杆坐标系下的位姿 "x y z roll pitch yaw"
//   <topic>         默认 <model>/kinematic_imu
//   <frame_id>      消息里的 frame_id，默认 imu_frame
//   <update_rate>   Hz，默认 200
//   <gravity>       m/s²，默认 9.81
//   <accel_noise>   加速度高斯噪声标准差 m/s²，默认 0
//   <gyro_noise>    角速度高斯噪声标准差 rad/s，默认 0
// ===========================================================================
#include <chrono>
#include <memory>
#include <random>
#include <string>

#include <ignition/gazebo/Conversions.hh>
#include <ignition/gazebo/Model.hh>
#include <ignition/gazebo/System.hh>
#include <ignition/gazebo/components/AngularVelocity.hh>
#include <ignition/gazebo/components/LinearVelocity.hh>
#include <ignition/gazebo/components/Pose.hh>
#include <ignition/math/Pose3.hh>
#include <ignition/msgs/imu.pb.h>
#include <ignition/plugin/Register.hh>
#include <ignition/transport/Node.hh>

namespace cs_gz_plugins
{
using namespace ignition;
using namespace ignition::gazebo;

class KinematicImu : public System, public ISystemConfigure, public ISystemPostUpdate
{
public:
  void Configure(const Entity & _entity, const std::shared_ptr<const sdf::Element> & _sdf,
                 EntityComponentManager & _ecm, EventManager &) override
  {
    Model model(_entity);
    if (!model.Valid(_ecm)) {
      ignerr << "[KinematicImu] 必须挂在 model 上" << std::endl;
      return;
    }
    const auto linkName = _sdf->Get<std::string>("link", "base_link").first;
    link_ = model.LinkByName(_ecm, linkName);
    if (link_ == kNullEntity) {
      ignerr << "[KinematicImu] 找不到 link [" << linkName << "]" << std::endl;
      return;
    }
    offset_ = _sdf->Get<math::Pose3d>("imu_pose", math::Pose3d::Zero).first;
    const auto topic = _sdf->Get<std::string>("topic", model.Name(_ecm) + "/kinematic_imu").first;
    frameId_ = _sdf->Get<std::string>("frame_id", "imu_frame").first;
    const double rate = _sdf->Get<double>("update_rate", 200.0).first;
    period_ = rate > 0 ? 1.0 / rate : 0.005;
    g_ = _sdf->Get<double>("gravity", 9.81).first;
    accNoise_ = _sdf->Get<double>("accel_noise", 0.0).first;
    gyroNoise_ = _sdf->Get<double>("gyro_noise", 0.0).first;
    pub_ = node_.Advertise<msgs::IMU>(topic);

    if (!_ecm.Component<components::WorldPose>(link_))
      _ecm.CreateComponent(link_, components::WorldPose());
    if (!_ecm.Component<components::WorldLinearVelocity>(link_))
      _ecm.CreateComponent(link_, components::WorldLinearVelocity());
    if (!_ecm.Component<components::WorldAngularVelocity>(link_))
      _ecm.CreateComponent(link_, components::WorldAngularVelocity());

    ignmsg << "[KinematicImu] link=" << linkName << " imu_pose=[" << offset_ << "] topic=[" << topic
           << "] " << rate << " Hz" << std::endl;
    ok_ = true;
  }

  void PostUpdate(const UpdateInfo & _info, const EntityComponentManager & _ecm) override
  {
    if (!ok_ || _info.paused) return;
    const auto * poseC = _ecm.Component<components::WorldPose>(link_);
    const auto * linC = _ecm.Component<components::WorldLinearVelocity>(link_);
    const auto * angC = _ecm.Component<components::WorldAngularVelocity>(link_);
    if (!poseC || !linC || !angC) return;

    const double now = std::chrono::duration<double>(_info.simTime).count();
    const auto & pose = poseC->Data();
    const math::Vector3d w = angC->Data();
    const math::Vector3d r = pose.Rot().RotateVector(offset_.Pos());  // 连杆原点 -> IMU，世界系
    const math::Vector3d vp = linC->Data() + w.Cross(r);              // IMU 安装点速度

    if (!started_) {
      started_ = true;
      t0_ = now;
      v0_ = vp;
      wSum_ = math::Vector3d::Zero;
      wN_ = 0;
      return;
    }
    wSum_ += w;
    ++wN_;
    const double T = now - t0_;
    if (T + 1e-9 < period_) return;

    const math::Vector3d a = (vp - v0_) / T;                          // 周期平均加速度，世界系
    const math::Quaterniond rImu = pose.Rot() * offset_.Rot();
    math::Vector3d f = rImu.RotateVectorReverse(a + math::Vector3d(0, 0, g_));
    math::Vector3d wi = rImu.RotateVectorReverse(wSum_ / static_cast<double>(wN_));
    if (accNoise_ > 0) f += math::Vector3d(nAcc_(rng_), nAcc_(rng_), nAcc_(rng_)) * accNoise_;
    if (gyroNoise_ > 0) wi += math::Vector3d(nAcc_(rng_), nAcc_(rng_), nAcc_(rng_)) * gyroNoise_;

    msgs::IMU msg;
    const auto stamp = std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::duration<double>(t0_ + T / 2));
    msg.mutable_header()->mutable_stamp()->set_sec(static_cast<int64_t>(stamp.count() / 1000000000LL));
    msg.mutable_header()->mutable_stamp()->set_nsec(static_cast<int32_t>(stamp.count() % 1000000000LL));
    auto * fr = msg.mutable_header()->add_data();
    fr->set_key("frame_id");
    fr->add_value(frameId_);
    msgs::Set(msg.mutable_orientation(), rImu);
    msgs::Set(msg.mutable_linear_acceleration(), f);
    msgs::Set(msg.mutable_angular_velocity(), wi);
    pub_.Publish(msg);

    t0_ = now;
    v0_ = vp;
    wSum_ = math::Vector3d::Zero;
    wN_ = 0;
  }

private:
  Entity link_{kNullEntity};
  math::Pose3d offset_;
  std::string frameId_;
  double period_{0.005}, g_{9.81}, accNoise_{0}, gyroNoise_{0};
  bool ok_{false}, started_{false};
  double t0_{0};
  math::Vector3d v0_, wSum_;
  int wN_{0};
  transport::Node node_;
  transport::Node::Publisher pub_;
  std::mt19937 rng_{12345};
  std::normal_distribution<double> nAcc_{0.0, 1.0};
};

}  // namespace cs_gz_plugins

IGNITION_ADD_PLUGIN(cs_gz_plugins::KinematicImu, ignition::gazebo::System,
                    cs_gz_plugins::KinematicImu::ISystemConfigure,
                    cs_gz_plugins::KinematicImu::ISystemPostUpdate)
IGNITION_ADD_PLUGIN_ALIAS(cs_gz_plugins::KinematicImu, "cs_gz_plugins::KinematicImu")
