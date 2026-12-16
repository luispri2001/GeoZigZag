#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <gazebo/gazebo.hh>
#include <gazebo/physics/physics.hh>
#include <gazebo/sensors/SensorManager.hh>
#include <gazebo/sensors/Sensor.hh>

namespace gazebo {
class PoseRecorder : public WorldPlugin {
 public:
  void Load(physics::WorldPtr world, sdf::ElementPtr options) override {
    world_ = world;
    output_.open(options->Get<std::string>("output"));
    if (!output_) {
      gzerr << "Cannot open experimental pose sidecar\n";
      return;
    }
    output_ << "stamp_ns,bx,by,bz,bqx,bqy,bqz,bqw,cx,cy,cz,cqx,cqy,cqz,cqw\n";
    output_ << std::setprecision(16);
    callback_ = event::Events::ConnectWorldUpdateEnd([this] { Record(); });
  }

 private:
  void Record() {
    if (!base_ || !parent_) {
      auto model = world_->ModelByName("wildboar_sim");
      if (!model) return;
      base_ = model->GetLink("base_link");
      for (auto sensor : sensors::SensorManager::Instance()->GetSensors()) {
        if (sensor->Name() != "zed_camera_sensor") continue;
        auto entity = world_->EntityByName(sensor->ParentName());
        parent_ = boost::dynamic_pointer_cast<physics::Link>(entity);
        mount_ = sensor->Pose();
        if (parent_) break;
      }
    }
    if (!base_ || !parent_) return;
    const auto now = world_->SimTime();
    const auto stamp = now.sec * 1000000000LL + now.nsec;
    if (stamp <= last_ || stamp - last_ < 5000000) return;
    last_ = stamp;
    const auto base = base_->WorldPose();
    const ignition::math::Pose3d optical(0, 0, 0, -1.5707963267948966, 0, -1.5707963267948966);
    // Gazebo's Pose3 multiplication composes parent * child.
    const auto camera = parent_->WorldPose() * mount_ * optical;
    output_ << stamp;
    Write(base);
    Write(camera);
    output_ << '\n';
    if (++rows_ % 100 == 0) output_.flush();
  }

  void Write(const ignition::math::Pose3d &p) {
    output_ << ',' << p.Pos().X() << ',' << p.Pos().Y() << ',' << p.Pos().Z()
            << ',' << p.Rot().X() << ',' << p.Rot().Y() << ',' << p.Rot().Z() << ',' << p.Rot().W();
  }

  physics::WorldPtr world_;
  physics::LinkPtr base_, parent_;
  ignition::math::Pose3d mount_;
  std::ofstream output_;
  event::ConnectionPtr callback_;
  long long last_ = -1;
  unsigned rows_ = 0;
};
GZ_REGISTER_WORLD_PLUGIN(PoseRecorder)
}  // namespace gazebo
