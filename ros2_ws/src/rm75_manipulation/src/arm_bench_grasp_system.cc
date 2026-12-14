#include <atomic>
#include <memory>
#include <string>

#include <ignition/gazebo/EntityComponentManager.hh>
#include <ignition/gazebo/Model.hh>
#include <ignition/gazebo/System.hh>
#include <ignition/gazebo/components/DetachableJoint.hh>
#include <ignition/gazebo/components/Model.hh>
#include <ignition/gazebo/components/Name.hh>

#include <ignition/common/Console.hh>
#include <ignition/msgs/empty.pb.h>
#include <ignition/msgs/stringmsg.pb.h>
#include <ignition/plugin/Register.hh>
#include <ignition/transport/Node.hh>

namespace rm75_manipulation
{
namespace gz_sim = ignition::gazebo;

/// Fortress's bundled DetachableJoint starts attached. The bench needs props
/// to stay on the table until the gripper has actually reached a pickup pose.
class ArmBenchGraspSystem final : public gz_sim::System,
                                 public gz_sim::ISystemConfigure,
                                 public gz_sim::ISystemPreUpdate
{
public:
  void Configure(const gz_sim::Entity &entity,
                 const std::shared_ptr<const sdf::Element> &config,
                 gz_sim::EntityComponentManager &,
                 gz_sim::EventManager &) override
  {
    model_ = entity;
    parent_link_name_ = config->Get<std::string>("parent_link");
    child_model_ = config->Get<std::string>("child_model");
    child_link_ = config->Get<std::string>("child_link");
    status_ = transport_.Advertise<ignition::msgs::StringMsg>(
        config->Get<std::string>("output_topic"));
    transport_.Subscribe(config->Get<std::string>("attach_topic"),
                         &ArmBenchGraspSystem::Attach, this);
    transport_.Subscribe(config->Get<std::string>("detach_topic"),
                         &ArmBenchGraspSystem::Detach, this);
    ignmsg << "Arm bench grasp system ready for " << child_model_ << "\n";
  }

  void PreUpdate(const gz_sim::UpdateInfo &info,
                 gz_sim::EntityComponentManager &ecm) override
  {
    if (info.paused)
      return;
    switch (request_.exchange(Request::None))
    {
      case Request::Attach:
      {
        if (joint_ == gz_sim::kNullEntity)
        {
          const auto child_entity = ecm.EntityByComponents(
              gz_sim::components::Model(), gz_sim::components::Name(child_model_));
          const auto child = gz_sim::Model(child_entity).LinkByName(ecm, child_link_);
          const auto parent = gz_sim::Model(model_).LinkByName(ecm, parent_link_name_);
          if (parent == gz_sim::kNullEntity || child == gz_sim::kNullEntity)
          {
            ignerr << "Arm bench grasp missing link for " << child_model_ << "\n";
            Publish("missing_link");
            return;
          }
          joint_ = ecm.CreateEntity();
          ecm.CreateComponent(joint_, gz_sim::components::DetachableJoint(
              {parent, child, "fixed"}));
        }
        Publish("attached");
        break;
      }
      case Request::Detach:
        if (joint_ != gz_sim::kNullEntity)
        {
          ecm.RequestRemoveEntity(joint_);
          joint_ = gz_sim::kNullEntity;
        }
        Publish("detached");
        break;
      case Request::None:
        break;
    }
  }

private:
  enum class Request { None, Attach, Detach };

  void Attach(const ignition::msgs::Empty &) { request_ = Request::Attach; }
  void Detach(const ignition::msgs::Empty &) { request_ = Request::Detach; }

  void Publish(const std::string &state)
  {
    ignition::msgs::StringMsg message;
    message.set_data(state);
    status_.Publish(message);
  }

  std::atomic<Request> request_{Request::None};
  gz_sim::Entity model_ = gz_sim::kNullEntity;
  gz_sim::Entity joint_ = gz_sim::kNullEntity;
  std::string parent_link_name_;
  std::string child_model_;
  std::string child_link_;
  ignition::transport::Node transport_;
  ignition::transport::Node::Publisher status_;
};
}

IGNITION_ADD_PLUGIN(rm75_manipulation::ArmBenchGraspSystem,
                    ignition::gazebo::System,
                    ignition::gazebo::ISystemConfigure,
                    ignition::gazebo::ISystemPreUpdate)
