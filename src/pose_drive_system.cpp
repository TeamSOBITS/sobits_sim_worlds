// Pose drive of a model's free links in Gazebo (gz Harmonic), as mujoco_sim_server's and the Isaac runner's pose
// drives (one drive semantics in every simulator): the floating rig's hands and head camera follow
// geometry_msgs/PoseStamped targets.
//
//   <plugin filename="sobits_pose_drive" name="sobits_sim_worlds::PoseDrive">
//     <namespace>en02_op_floating</namespace>       relative topics resolve under it
//     <frame_pose>x y z qw qx qy qz</frame_pose>    world pose of the targets' frame (frame_id not world / empty)
//     <frequency>10</frequency> <damping>1</damping> (Hz, ratio) of the mass-normalized PD
//     <max_force>50</max_force> <max_torque>5</max_torque>   clamp of the PD wrench; gravity is compensated on top
//     <tf_rate>50</tf_rate>                          <tf_frame> -> <link> on /tf (0: off)
//     <tf_frame>world</tf_frame>                     another frame is the one at frame_pose
//     <drive><link>hand_left_cmc_link</link><topic>hand_left/pose_target</topic></drive>
//     <drive><link>head_camera_link</link><topic>head_camera/pose_target</topic><kinematic>true</kinematic></drive>
//   </plugin>
//
// A link gets the clamped wrench every step at its centre of mass, with its subtree's weight (the links below it
// through the model's joints) and that weight's moment; a kinematic link (no gravity) gets the velocity that reaches the target
// in one step, MuJoCo's mocap body. With no target yet, or after a reset, the link holds where it is.
#include <array>
#include <map>
#include <sstream>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <gz/math/Helpers.hh>
#include <gz/math/Inertial.hh>
#include <gz/math/Matrix3.hh>
#include <gz/math/Pose3.hh>
#include <gz/math/Quaternion.hh>
#include <gz/math/Vector3.hh>
#include <gz/plugin/Register.hh>
#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/ChildLinkName.hh>
#include <gz/sim/components/Gravity.hh>
#include <gz/sim/components/Joint.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/ParentEntity.hh>
#include <gz/sim/components/ParentLinkName.hh>
#include <gz/sim/components/World.hh>
#include <sdf/Element.hh>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2_msgs/msg/tf_message.hpp>

namespace sobits_sim_worlds
{
using gz::math::Pose3d;
using gz::math::Quaterniond;
using gz::math::Vector3d;

namespace
{
Vector3d clamp(const Vector3d& v, double limit)
{
  const double n = v.Length();
  return n > limit ? v * (limit / n) : v;
}

// Rotation vector of q (the short way round)
Vector3d rotvec(Quaterniond q)
{
  if (q.W() < 0)
  {
    q = Quaterniond(-q.W(), -q.X(), -q.Y(), -q.Z());
  }
  const Vector3d v(q.X(), q.Y(), q.Z());
  const double s = v.Length();
  return s < 1e-12 ? Vector3d::Zero : v / s * 2.0 * std::atan2(s, q.W());
}

builtin_interfaces::msg::Time stamp(std::chrono::steady_clock::duration t)
{
  const auto ns = std::chrono::duration_cast<std::chrono::nanoseconds>(t).count();
  builtin_interfaces::msg::Time out;
  out.sec = static_cast<int32_t>(ns / 1000000000);
  out.nanosec = static_cast<uint32_t>(ns % 1000000000);
  return out;
}
}  // namespace

struct Drive
{
  std::string link_name, topic;
  bool kinematic{false};
  gz::sim::Entity link{gz::sim::kNullEntity};
  std::vector<gz::sim::Entity> subtree;  // the link and every link below it through the model's joints
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr sub;
  std::mutex mutex;
  bool has_target{false}, has_hold{false};
  Pose3d target, hold;
};

class PoseDrive : public gz::sim::System, public gz::sim::ISystemConfigure, public gz::sim::ISystemPreUpdate
{
public:
  ~PoseDrive() override
  {
    if (executor_)
    {
      executor_->cancel();
    }
    if (spin_.joinable())
    {
      spin_.join();
    }
  }

  void Configure(const gz::sim::Entity& entity, const std::shared_ptr<const sdf::Element>& sdf,
                 gz::sim::EntityComponentManager& ecm, gz::sim::EventManager&) override
  {
    model_ = gz::sim::Model(entity);
    const auto get = [&sdf](const std::string& key, double fallback) {
      return sdf->HasElement(key) ? sdf->Get<double>(key) : fallback;
    };
    frequency_ = get("frequency", 10.0);
    damping_ = get("damping", 1.0);
    max_force_ = get("max_force", 50.0);
    max_torque_ = get("max_torque", 5.0);
    tf_rate_ = get("tf_rate", 50.0);
    tf_frame_ = sdf->HasElement("tf_frame") ? sdf->Get<std::string>("tf_frame") : "world";
    if (sdf->HasElement("frame_pose"))
    {
      std::istringstream in(sdf->Get<std::string>("frame_pose"));
      std::array<double, 7> v{0, 0, 0, 1, 0, 0, 0};
      for (auto& x : v)
      {
        in >> x;
      }
      frame_ = Pose3d(Vector3d(v[0], v[1], v[2]), Quaterniond(v[3], v[4], v[5], v[6]));
    }
    const std::string ns = sdf->HasElement("namespace") ? sdf->Get<std::string>("namespace") : "";
    if (!rclcpp::ok())
    {
      rclcpp::init(0, nullptr, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
    }
    node_ = std::make_shared<rclcpp::Node>(model_.Name(ecm) + "_pose_drive", ns);
    tf_pub_ = node_->create_publisher<tf2_msgs::msg::TFMessage>("/tf", rclcpp::QoS(100));
    auto elem = std::const_pointer_cast<sdf::Element>(sdf);
    for (auto d = elem->FindElement("drive"); d; d = d->GetNextElement("drive"))
    {
      auto drive = std::make_shared<Drive>();
      drive->link_name = d->Get<std::string>("link");
      drive->topic = d->Get<std::string>("topic");
      drive->kinematic = d->HasElement("kinematic") && d->Get<bool>("kinematic");
      Drive* raw = drive.get();
      drive->sub = node_->create_subscription<geometry_msgs::msg::PoseStamped>(
          drive->topic, rclcpp::SensorDataQoS(),
          [this, raw](const geometry_msgs::msg::PoseStamped& msg) { on_target(*raw, msg); });
      RCLCPP_INFO(node_->get_logger(), "pose drive of %s on %s%s", drive->link_name.c_str(),
                  drive->sub->get_topic_name(), drive->kinematic ? " (kinematic)" : "");
      drives_.push_back(drive);
    }
    executor_ = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
    executor_->add_node(node_);
    spin_ = std::thread([this]() { executor_->spin(); });
  }

  void PreUpdate(const gz::sim::UpdateInfo& info, gz::sim::EntityComponentManager& ecm) override
  {
    if (info.paused)
    {
      return;
    }
    if (info.simTime < last_)  // reset: hold where the links are
    {
      for (auto& d : drives_)
      {
        std::lock_guard<std::mutex> lock(d->mutex);
        d->has_target = d->has_hold = false;
      }
      next_tf_ = {};
    }
    last_ = info.simTime;
    if (!resolved_ && !resolve(ecm))
    {
      return;
    }
    const auto* g = ecm.Component<gz::sim::components::Gravity>(gz::sim::worldEntity(ecm));
    const Vector3d gravity = g ? g->Data() : Vector3d(0, 0, -9.81);
    const double dt = std::chrono::duration<double>(info.dt).count();
    tf2_msgs::msg::TFMessage tf;
    const bool publish_tf = tf_rate_ > 0 && info.simTime >= next_tf_;
    for (auto& d : drives_)
    {
      gz::sim::Link link(d->link);
      const auto pose = link.WorldPose(ecm);
      if (!pose)
      {
        continue;
      }
      Pose3d target;
      {
        std::lock_guard<std::mutex> lock(d->mutex);
        if (!d->has_hold)
        {
          d->hold = *pose;
          d->has_hold = true;
        }
        target = d->has_target ? d->target : d->hold;
      }
      if (d->kinematic)
      {
        // The velocity that reaches the target in this step, set in the link frame (Link::Set*Velocity)
        const Vector3d v = (target.Pos() - pose->Pos()) / dt;
        const Vector3d w = rotvec(target.Rot() * pose->Rot().Inverse()) / dt;
        link.SetLinearVelocity(ecm, pose->Rot().RotateVectorReverse(v));
        link.SetAngularVelocity(ecm, pose->Rot().RotateVectorReverse(w));
      }
      else if (dt > 0)
      {
        apply_wrench(*d, link, *pose, target, gravity, ecm);
      }
      if (publish_tf)
      {
        // in the frame at frame_pose unless world
        const Pose3d p = tf_frame_ == "world" ? *pose : frame_.Inverse() * *pose;
        geometry_msgs::msg::TransformStamped t;
        t.header.stamp = stamp(info.simTime);
        t.header.frame_id = tf_frame_;
        t.child_frame_id = d->link_name;
        t.transform.translation.x = p.Pos().X();
        t.transform.translation.y = p.Pos().Y();
        t.transform.translation.z = p.Pos().Z();
        t.transform.rotation.x = p.Rot().X();
        t.transform.rotation.y = p.Rot().Y();
        t.transform.rotation.z = p.Rot().Z();
        t.transform.rotation.w = p.Rot().W();
        tf.transforms.push_back(t);
      }
    }
    if (publish_tf && !tf.transforms.empty())
    {
      tf_pub_->publish(tf);
      next_tf_ = info.simTime + std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                                    std::chrono::duration<double>(1.0 / tf_rate_));
    }
  }

private:
  void on_target(Drive& d, const geometry_msgs::msg::PoseStamped& msg)
  {
    const auto& p = msg.pose.position;
    const auto& o = msg.pose.orientation;
    Quaterniond q = (o.w == 0 && o.x == 0 && o.y == 0 && o.z == 0) ? Quaterniond::Identity :
                                                                      Quaterniond(o.w, o.x, o.y, o.z);
    q.Normalize();
    Pose3d target(Vector3d(p.x, p.y, p.z), q);
    if (!msg.header.frame_id.empty() && msg.header.frame_id != "world")
    {
      target = frame_ * target;
    }
    std::lock_guard<std::mutex> lock(d.mutex);
    d.target = target;
    d.has_target = true;
  }

  // Links by name and their subtrees through the model's joints; false until all exist
  bool resolve(gz::sim::EntityComponentManager& ecm)
  {
    std::map<std::string, std::vector<std::string>> children;
    for (const auto j : model_.Joints(ecm))
    {
      const auto* parent = ecm.Component<gz::sim::components::ParentLinkName>(j);
      const auto* child = ecm.Component<gz::sim::components::ChildLinkName>(j);
      if (parent && child)
      {
        children[parent->Data()].push_back(child->Data());
      }
    }
    for (auto& d : drives_)
    {
      d->link = model_.LinkByName(ecm, d->link_name);
      if (d->link == gz::sim::kNullEntity)
      {
        return false;
      }
      d->subtree.clear();
      std::vector<std::string> queue{d->link_name};
      while (!queue.empty())
      {
        const std::string name = queue.back();
        queue.pop_back();
        const auto e = model_.LinkByName(ecm, name);
        if (e == gz::sim::kNullEntity)
        {
          continue;
        }
        d->subtree.push_back(e);
        gz::sim::Link(e).EnableVelocityChecks(ecm, true);
        for (const auto& c : children[name])
        {
          queue.push_back(c);
        }
      }
      RCLCPP_INFO(node_->get_logger(), "%s: %zu link(s) driven", d->link_name.c_str(), d->subtree.size());
    }
    resolved_ = true;
    return true;
  }

  void apply_wrench(const Drive& d, const gz::sim::Link& link, const Pose3d& pose, const Pose3d& target,
                    const Vector3d& gravity, gz::sim::EntityComponentManager& ecm) const
  {
    // Mass, centre of mass and composite inertia (world axes, about the centre of mass) of the subtree
    double mass = 0;
    Vector3d com;
    std::vector<std::pair<double, gz::math::Inertiald>> parts;
    for (const auto e : d.subtree)
    {
      const auto inertial = gz::sim::Link(e).WorldInertial(ecm);
      if (!inertial)
      {
        continue;
      }
      const double m = inertial->MassMatrix().Mass();
      mass += m;
      com += inertial->Pose().Pos() * m;
      parts.emplace_back(m, *inertial);
    }
    if (mass <= 0)
    {
      return;
    }
    com /= mass;
    gz::math::Matrix3d inertia = gz::math::Matrix3d::Zero;
    for (const auto& [m, in] : parts)
    {
      const Vector3d r = in.Pose().Pos() - com;
      inertia = inertia + in.Moi() + (gz::math::Matrix3d::Identity * r.Dot(r) -
                             gz::math::Matrix3d(r.X() * r.X(), r.X() * r.Y(), r.X() * r.Z(), r.Y() * r.X(),
                                                r.Y() * r.Y(), r.Y() * r.Z(), r.Z() * r.X(), r.Z() * r.Y(),
                                                r.Z() * r.Z())) * m;
    }
    const double w = 2.0 * GZ_PI * frequency_, kp = w * w, kd = 2.0 * damping_ * w;
    const Vector3d vel = link.WorldLinearVelocity(ecm).value_or(Vector3d::Zero);
    const Vector3d spin = link.WorldAngularVelocity(ecm).value_or(Vector3d::Zero);
    const Vector3d force = clamp((kp * (target.Pos() - pose.Pos()) - kd * vel) * mass, max_force_);
    const Vector3d err = rotvec(target.Rot() * pose.Rot().Inverse());
    Vector3d torque;
    for (int i = 0; i < 3; i++)
    {
      torque[i] = std::max(inertia(i, i), 1e-4) * (kp * err[i] - kd * spin[i]);
    }
    torque = clamp(torque, max_torque_);
    // At the link's centre of mass (MuJoCo: xipos), with the subtree's weight and its moment about that point
    const Vector3d at = link.WorldInertialPose(ecm).value_or(pose).Pos();
    const Vector3d weight = -gravity * mass;
    link.AddWorldWrench(ecm, force + weight, torque + (com - at).Cross(weight),
                        pose.Rot().RotateVectorReverse(at - pose.Pos()));
  }

  gz::sim::Model model_;
  std::vector<std::shared_ptr<Drive>> drives_;
  bool resolved_{false};
  Pose3d frame_;
  double frequency_{10}, damping_{1}, max_force_{50}, max_torque_{5}, tf_rate_{50};
  std::string tf_frame_{"world"};
  std::chrono::steady_clock::duration last_{}, next_tf_{};
  rclcpp::Node::SharedPtr node_;
  rclcpp::Publisher<tf2_msgs::msg::TFMessage>::SharedPtr tf_pub_;
  std::shared_ptr<rclcpp::executors::SingleThreadedExecutor> executor_;
  std::thread spin_;
};
}  // namespace sobits_sim_worlds

GZ_ADD_PLUGIN(sobits_sim_worlds::PoseDrive, gz::sim::System, sobits_sim_worlds::PoseDrive::ISystemConfigure,
              sobits_sim_worlds::PoseDrive::ISystemPreUpdate)
