// Kinematic display only: no effort commands, root motion or navigation data.
// Keep Gazebo's meshes in the same poses as the RViz JointState model.
#include <mutex>
#include <cmath>
#include <string>
#include <vector>
#include <ignition/gazebo/System.hh>
#include <ignition/gazebo/Model.hh>
#include <ignition/gazebo/components/Name.hh>
#include <ignition/gazebo/components/ParentEntity.hh>
#include <ignition/gazebo/components/Pose.hh>
#include <ignition/gazebo/components/Visual.hh>
#include <ignition/msgs/pose_v.pb.h>
#include <ignition/msgs/Utility.hh>
#include <ignition/plugin/Register.hh>
#include <ignition/transport/Node.hh>

namespace g1_simulation {
class WalkingVisuals : public ignition::gazebo::System,
    public ignition::gazebo::ISystemConfigure,
    public ignition::gazebo::ISystemPreUpdate {
 public:
  void Configure(const ignition::gazebo::Entity &entity,
      const std::shared_ptr<const sdf::Element> &sdf,
      ignition::gazebo::EntityComponentManager &ecm,
      ignition::gazebo::EventManager &) override {
    ignition::gazebo::Model model(entity);
    const auto body = model.LinkByName(ecm, "base_footprint");
    auto item = sdf->FindElement("visual_name");
    while (item) {
      visuals_.push_back(ecm.EntityByComponents(
          ignition::gazebo::components::ParentEntity(body),
          ignition::gazebo::components::Visual(),
          ignition::gazebo::components::Name(item->Get<std::string>())));
      item = item->GetNextElement("visual_name");
    }
    node_.Subscribe("/simulation/body_visual_poses", &WalkingVisuals::OnPoses, this);
  }

  void PreUpdate(const ignition::gazebo::UpdateInfo &info,
      ignition::gazebo::EntityComponentManager &ecm) override {
    if (info.paused) return;
    std::lock_guard<std::mutex> lock(mutex_);
    if (!pending_ || static_cast<size_t>(poses_.pose_size()) != visuals_.size()) return;
    for (size_t i = 0; i < visuals_.size(); ++i) {
      if (visuals_[i] == ignition::gazebo::kNullEntity) continue;
      const auto &msg = poses_.pose(static_cast<int>(i));
      const auto &p = msg.position();
      const auto &q = msg.orientation();
      if (!std::isfinite(p.x()+p.y()+p.z()+q.x()+q.y()+q.z()+q.w())) continue;
      ecm.SetComponentData<ignition::gazebo::components::Pose>(visuals_[i],
          ignition::math::Pose3d(ignition::math::Vector3d(p.x(),p.y(),p.z()),
          ignition::math::Quaterniond(q.w(),q.x(),q.y(),q.z())));
    }
    pending_ = false;
  }

 private:
  void OnPoses(const ignition::msgs::Pose_V &msg) {
    std::lock_guard<std::mutex> lock(mutex_);
    poses_ = msg;
    pending_ = true;
  }
  ignition::transport::Node node_;
  std::mutex mutex_;
  ignition::msgs::Pose_V poses_;
  std::vector<ignition::gazebo::Entity> visuals_;
  bool pending_ = false;
};
}  // namespace g1_simulation

IGNITION_ADD_PLUGIN(g1_simulation::WalkingVisuals, ignition::gazebo::System,
    g1_simulation::WalkingVisuals::ISystemConfigure,
    g1_simulation::WalkingVisuals::ISystemPreUpdate)
