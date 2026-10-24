// Adapter for gazebo_plugins 3.9.0: a time-only reset does not call ModelPlugin::Reset.
#include <gazebo/common/Events.hh>
#include <gazebo/common/Console.hh>
#include <gazebo/physics/Model.hh>
#include <gazebo/physics/World.hh>
#include <gazebo_plugins/gazebo_ros_diff_drive.hpp>

namespace tony_slam
{
class ResetSafeDiffDrive : public gazebo_plugins::GazeboRosDiffDrive
{
protected:
  void Load(gazebo::physics::ModelPtr model, sdf::ElementPtr sdf) override
  {
    world_ = model->GetWorld();
    last_time_ = world_->SimTime();
    // The official plugin still owns wheel control and encoder odometry.
    GazeboRosDiffDrive::Load(model, sdf);
    reset_connection_ = gazebo::event::Events::ConnectWorldUpdateEnd([this]() {
      const auto now = world_->SimTime();
      if (now < last_time_) {
        // At update end the upstream encoder has consumed the negative dt.
        // Clear that transient integration and its cached command before the
        // next update can publish. No world pose enters the odometry estimate.
        GazeboRosDiffDrive::Reset();
        gzwarn << "Simulation time moved backwards; reset diff-drive update time and command\n";
      }
      last_time_ = now;
    });
  }

private:
  gazebo::physics::WorldPtr world_;
  gazebo::common::Time last_time_;
  gazebo::event::ConnectionPtr reset_connection_;
};
GZ_REGISTER_MODEL_PLUGIN(ResetSafeDiffDrive)
}  // namespace tony_slam
