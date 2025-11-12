#include <gazebo/gazebo.hh>
#include <gazebo/physics/physics.hh>
#include <gazebo/common/Events.hh>
#include <ignition/math/Pose3.hh>
#include <iostream>

namespace gazebo
{
  // This plugin attaches to a specific model and prints its pose every update
  class PublishPosePlugin : public ModelPlugin
  {
  public:
    void Load(physics::ModelPtr model, sdf::ElementPtr /*_sdf*/) override
    {
      // Store the pointer to the model
      this->model = model;

      std::cout << "[PublishPosePlugin] Loaded for model: "
                << model->GetName() << std::endl;

      // Connect to the simulation update event (called at every simulation iteration)
      this->updateConnection = event::Events::ConnectWorldUpdateBegin(
        [this](const common::UpdateInfo &info)
        {
          this->OnUpdate(info);
        });
    }

  private:
    // Called every simulation iteration
    void OnUpdate(const common::UpdateInfo & /*info*/)
    {
      // Get pose in world frame
      ignition::math::Pose3d pose = this->model->WorldPose();
      ignition::math::Vector3d pos = pose.Pos();
      ignition::math::Vector3d rot = pose.Rot().Euler();  // RPY in radians

      std::cout << "[Pose] "
                << "x: " << pos.X() << "  "
                << "y: " << pos.Y() << "  "
                << "z: " << pos.Z() << "  "
                << "roll: " << rot.X() << "  "
                << "pitch: " << rot.Y() << "  "
                << "yaw: " << rot.Z()
                << std::endl;
    }

  private:
    physics::ModelPtr model;
    event::ConnectionPtr updateConnection;
  };

  // Register this plugin with the simulator
  GZ_REGISTER_MODEL_PLUGIN(PublishPosePlugin)
}
