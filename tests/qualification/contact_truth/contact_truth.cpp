#include <array>
#include <chrono>
#include <cstddef>

#include <gz/msgs/int32_v.pb.h>
#include <gz/plugin/Register.hh>
#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/System.hh>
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
    const auto seconds = floor<std::chrono::seconds>(info.simTime);
    auto* stamp = sample.mutable_header()->mutable_stamp();
    stamp->set_sec(seconds.count());
    stamp->set_nsec(duration_cast<nanoseconds>(info.simTime - seconds).count());
    for (const auto* foot : feet_) {
      sample.add_data(groundContact(entities, foot));
    }
    publisher_.Publish(sample);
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

  static int groundContact(const gz::sim::EntityComponentManager& entities, const char* foot)
  {
    int state = -1;
    entities.Each<components::Name, components::ContactSensorData>(
      [&](gz::sim::Entity collision, const components::Name* name,
          const components::ContactSensorData* contacts) {
        if (name->Data() != foot || !modelIs(entities, collision, "spot")) {
          return true;
        }
        state = 0;
        for (const auto& pair : contacts->Data().contact()) {
          if (modelIs(entities, pair.collision1().id(), "ground_plane") ||
              modelIs(entities, pair.collision2().id(), "ground_plane")) {
            state = 1;
            break;
          }
        }
        return false;
      });
    return state;
  }

  const std::array<const char*, 4> feet_{
    "lf_foot_collision", "lh_foot_collision", "rf_foot_collision", "rh_foot_collision"};
  std::chrono::steady_clock::duration last_sample_{};
  gz::transport::Node node_;
  gz::transport::Node::Publisher publisher_{
    node_.Advertise<gz::msgs::Int32_V>("/qualification/foot_contact_truth")};
};
}

GZ_ADD_PLUGIN(wolf::qualification::ContactTruth, gz::sim::System, gz::sim::ISystemPostUpdate)
GZ_ADD_PLUGIN_ALIAS(wolf::qualification::ContactTruth, "wolf::qualification::ContactTruth")
