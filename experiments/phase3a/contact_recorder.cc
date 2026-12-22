// Private physics diagnostics. No ROS publisher and no controller inputs.
#include <fstream>
#include <stdexcept>
#include <gazebo/gazebo.hh>
#include <gazebo/physics/physics.hh>
#include <gazebo/physics/ContactManager.hh>
#include <gazebo/physics/Contact.hh>

namespace gazebo {
class CropContacts : public WorldPlugin {
 public:
  void Load(physics::WorldPtr world, sdf::ElementPtr options) override {
    world_ = world;
    stream_.open(options->Get<std::string>("output"));
    if (!stream_) throw std::runtime_error("Contact output unavailable");
    stream_ << "stamp_ns,collision1,collision2,x,y,z,points\n";
    manager_ = world->Physics()->GetContactManager();
    manager_->SetNeverDropContacts(true);
    callback_ = event::Events::ConnectWorldUpdateEnd([this] { Record(); });
  }

 private:
  void Record() {
    const auto now = world_->SimTime();
    const auto ns = now.sec * 1000000000LL + now.nsec;
    for (unsigned i = 0; i < manager_->GetContactCount(); ++i) {
      auto c = manager_->GetContact(i);
      if (!c || !c->collision1 || !c->collision2 || !c->count) continue;
      auto a = c->collision1->GetScopedName();
      auto b = c->collision2->GetScopedName();
      if (a.find("wildboar_sim::") != 0 && b.find("wildboar_sim::") != 0) continue;
      auto p = c->positions[0];
      stream_ << ns << ',' << a << ',' << b << ',' << p.X() << ',' << p.Y()
              << ',' << p.Z() << ',' << c->count << '\n';
    }
    if (ns - last_ >= 100000000) {
      stream_.flush();
      last_ = ns;
    }
  }
  long long last_ = 0;
  physics::WorldPtr world_;
  physics::ContactManager *manager_ = nullptr;
  std::ofstream stream_;
  event::ConnectionPtr callback_;
};
GZ_REGISTER_WORLD_PLUGIN(CropContacts)
}
