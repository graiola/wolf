#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>

#include <gz/msgs/double_v.pb.h>
#include <gz/msgs/int32_v.pb.h>
#include <gz/msgs/pose_v.pb.h>
#include <gz/msgs/Utility.hh>
#include <gz/plugin/Register.hh>
#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/System.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/ContactSensorData.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/ParentEntity.hh>
#include <gz/transport/Node.hh>

namespace wolf::qualification
{
namespace components = gz::sim::components;

class ContactTruth : public gz::sim::System, public gz::sim::ISystemPostUpdate
{
public:
  void PostUpdate(const gz::sim::UpdateInfo& info,
                  const gz::sim::EntityComponentManager& entities) override
  {
    using namespace std::chrono;
    if (info.paused ||
        (info.simTime >= last_sample_ && info.simTime - last_sample_ < milliseconds(4))) {
      return;
    }
    last_sample_ = info.simTime;

    gz::msgs::Int32_V sample;
    gz::msgs::Double_V forces;
    gz::msgs::Pose_V poses;
    const auto seconds = floor<std::chrono::seconds>(info.simTime);
    auto* stamp = sample.mutable_header()->mutable_stamp();
    stamp->set_sec(seconds.count());
    stamp->set_nsec(duration_cast<nanoseconds>(info.simTime - seconds).count());
    // Double_V has no Header. The first two values carry the same exact
    // integer seconds and nanoseconds as the contact label message.
    *poses.mutable_header() = sample.header();
    forces.add_data(static_cast<double>(stamp->sec()));
    forces.add_data(static_cast<double>(stamp->nsec()));
    for (const auto* foot : feet_) {
      const auto contact = groundContact(entities, foot);
      sample.add_data(contact.state);
      forces.add_data(contact.normal_force);
      if (contact.link != gz::sim::kNullEntity) {
        auto* pose = poses.add_pose();
        gz::msgs::Set(pose, gz::sim::worldPose(contact.link, entities));
        pose->set_name(entities.Component<components::Name>(contact.link)->Data());
      }
    }
    publisher_.Publish(sample);
    force_publisher_.Publish(forces);
    pose_publisher_.Publish(poses);
  }

private:
  static bool modelIs(const gz::sim::EntityComponentManager& entities,
                      gz::sim::Entity collision, const char* model)
  {
    const auto* link = entities.Component<components::ParentEntity>(collision);
    if (!link) {
      return false;
    }
    const auto* parent = entities.Component<components::ParentEntity>(link->Data());
    const auto* name = parent ? entities.Component<components::Name>(parent->Data()) : nullptr;
    return name && name->Data() == model;
  }

  static bool isSupportSurface(const gz::sim::EntityComponentManager& entities, gz::sim::Entity collision)
  {
    return modelIs(entities, collision, "ground_plane") ||
           modelIs(entities, collision, "qualification_support_tile");
  }

  struct FootContact
  {
    int state;
    double normal_force;
    gz::sim::Entity link;
  };

  static FootContact groundContact(const gz::sim::EntityComponentManager& entities, const char* foot)
  {
    FootContact result{-1, -1.0, gz::sim::kNullEntity};
    entities.Each<components::Name, components::ContactSensorData>(
      [&](gz::sim::Entity collision, const components::Name* name,
          const components::ContactSensorData* contacts) {
        if (name->Data() != foot || !modelIs(entities, collision, "spot")) {
          return true;
        }
        result = {0, 0.0, entities.Component<components::ParentEntity>(collision)->Data()};
        for (const auto& pair : contacts->Data().contact()) {
          const bool ground_is_first = isSupportSurface(entities, pair.collision1().id());
          if (!ground_is_first && !isSupportSurface(entities, pair.collision2().id())) {
            continue;
          }
          result.state = 1;
          if (!pair.wrench_size() || result.normal_force < 0.0) {
            result.normal_force = -1.0;
            continue;
          }
          for (const auto& wrench : pair.wrench()) {
            const auto& foot_wrench = ground_is_first ? wrench.body_2_wrench() : wrench.body_1_wrench();
            // The qualification world is horizontal. Record the magnitude of
            // the reported vertical reaction from each physics contact point.
            result.normal_force += std::abs(foot_wrench.force().z());
          }
        }
        return false;
      });
    return result;
  }

  const std::array<const char*, 4> feet_{
    "lf_foot_collision", "lh_foot_collision", "rf_foot_collision", "rh_foot_collision"};
  std::chrono::steady_clock::duration last_sample_{};
  gz::transport::Node node_;
  gz::transport::Node::Publisher publisher_{
    node_.Advertise<gz::msgs::Int32_V>("/qualification/foot_contact_truth")};
  gz::transport::Node::Publisher force_publisher_{
    node_.Advertise<gz::msgs::Double_V>("/qualification/foot_contact_physics_force")};
  gz::transport::Node::Publisher pose_publisher_{
    node_.Advertise<gz::msgs::Pose_V>("/qualification/foot_physics_pose")};
};
}

GZ_ADD_PLUGIN(wolf::qualification::ContactTruth, gz::sim::System, gz::sim::ISystemPostUpdate)
GZ_ADD_PLUGIN_ALIAS(wolf::qualification::ContactTruth, "wolf::qualification::ContactTruth")
