// Lets animated people walk around closed routes.
//
// They step aside for the robot as far as people do without thinking. When that is not enough they
// stop and wait, and turn back when it takes too long. The judge counts both against the robot. Everything depends on the time of the simulation alone, so the same
// world always has the same people, until the robot gets in their way.
#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <string>
#include <vector>

#include <gz/math/Angle.hh>
#include <gz/math/Pose3.hh>
#include <gz/msgs/pose_v.pb.h>
#include <gz/plugin/Register.hh>
#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/System.hh>
#include <gz/sim/components/Actor.hh>
#include <gz/sim/components/Model.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/Pose.hh>
#include <gz/transport/Node.hh>

namespace sim = gz::sim;
namespace components = gz::sim::components;
using gz::math::Pose3d;
using gz::math::Vector2d;

namespace
{

constexpr double kStep = 1.25;  // m, walked during one cycle of the animation
constexpr double kTurn = 3.0;  // rad/s
constexpr double kAhead = 0.9;  // m; the robot blocks the way if it is in front, closer than this,
constexpr double kAside = 0.65;  // m; and no further than this to the side
constexpr double kDodge = 0.45;  // m that people step aside
constexpr double kNotice = 2.5;  // m; from this distance on they do
constexpr double kSidestep = 0.5;  // m/s
constexpr double kBody = 0.6;  // m between the middles; closer people do not come by themselves
constexpr double kClear = 0.25;  // m more in both directions until a person walks on
constexpr double kPatience = 6.0;  // s until a blocked person turns back
constexpr double kPublish = 0.05;  // s between two messages

struct Point
{
  Vector2d place;
  double wait;  // s to stay there
};

struct Person
{
  std::string name;
  double speed;
  std::vector<Point> route;  // after the last point comes the first
  double cycle;  // s of the animation

  sim::Entity entity = sim::kNullEntity;
  Vector2d place;
  double heading = 0;
  std::size_t next = 1;
  bool back = false;
  double rest = 0;  // s left to stay here
  Vector2d dodge;  // from the route, for the robot
  double held = 0;  // s the robot has been in the way
  double animation = 0;  // s
};

class People : public sim::System, public sim::ISystemConfigure, public sim::ISystemPreUpdate
{
public:
  void Configure(
    const sim::Entity &, const std::shared_ptr<const sdf::Element> & sdf,
    sim::EntityComponentManager &, sim::EventManager &) override
  {
    robot_name_ = sdf->Get<std::string>("robot", "rover").first;
    for (auto e = sdf->FindElement("person"); e; e = e->GetNextElement("person")) {
      Person person;
      person.name = e->Get<std::string>("name");
      person.speed = e->Get<double>("speed", 1.0).first;
      person.cycle = e->Get<double>("cycle", 1.125).first;
      for (auto p = e->FindElement("point"); p; p = p->GetNextElement("point")) {
        person.route.push_back({p->Get<Vector2d>(), p->Get<double>("wait", 0.0).first});
      }
      if (person.route.size() < 2) {
        gzerr << "The route of " << person.name << " needs two points.\n";
        continue;
      }
      person.place = person.route.front().place;
      const auto way = person.route[1].place - person.place;
      person.heading = std::atan2(way.Y(), way.X());
      person.rest = e->Get<double>("delay", 0.0).first;
      people_.push_back(person);
    }
    publisher_ = node_.Advertise<gz::msgs::Pose_V>("people");
  }

  void PreUpdate(const sim::UpdateInfo & info, sim::EntityComponentManager & ecm) override
  {
    if (info.paused) {return;}
    const double dt = std::chrono::duration<double>(info.dt).count();
    if (robot_ == sim::kNullEntity) {
      robot_ = ecm.EntityByComponents(components::Model(), components::Name(robot_name_));
    }
    const auto robot = robot_ == sim::kNullEntity ? nullptr : ecm.Component<components::Pose>(robot_);
    for (auto & person : people_) {
      if (person.entity == sim::kNullEntity && !find(person, ecm)) {continue;}
      const auto before = person;
      if (robot) {step_aside(person, robot->Data(), dt);}
      if (robot && blocked(person, robot->Data())) {
        person.held += dt;
        if (person.held > kPatience) {
          person.held = 0;
          person.back = !person.back;
          person.next = following(person);
        }
      } else {
        person.held = 0;
        walk(person, dt);
      }
      if (robot && walks_into(before, person, robot->Data())) {
        person.place = before.place;
        person.dodge = before.dodge;
        person.held = before.held + dt;
      }
      show(person, ecm);
    }
    const double now = std::chrono::duration<double>(info.simTime).count();
    if (now - published_ >= kPublish) {
      published_ = now;
      publish(info);
    }
  }

private:
  static bool find(Person & person, sim::EntityComponentManager & ecm)
  {
    person.entity = ecm.EntityByComponents(components::Name(person.name));
    if (person.entity == sim::kNullEntity) {return false;}
    std::string animation = "walk";
    if (const auto actor = ecm.Component<components::Actor>(person.entity)) {
      if (actor->Data().AnimationCount() > 0) {
        animation = actor->Data().AnimationByIndex(0)->Name();
      }
    }
    // With a trajectory pose the actor does as it is told instead of following a script.
    set<components::AnimationName>(person.entity, animation, ecm);
    set<components::AnimationTime>(person.entity, std::chrono::steady_clock::duration(0), ecm);
    set<components::TrajectoryPose>(person.entity, Pose3d::Zero, ecm);
    set<components::Pose>(person.entity, Pose3d::Zero, ecm);
    return true;
  }

  template<typename Component, typename Value>
  static void set(sim::Entity entity, const Value & value, sim::EntityComponentManager & ecm)
  {
    if (auto component = ecm.Component<Component>(entity)) {
      component->Data() = value;
    } else {
      ecm.CreateComponent(entity, Component(value));
    }
    ecm.SetChanged(entity, Component::typeId, sim::ComponentState::OneTimeChange);
  }

  static std::size_t following(const Person & person)
  {
    const auto count = person.route.size();
    return (person.next + (person.back ? count - 1 : 1)) % count;
  }

  static void step_aside(Person & person, const Pose3d & robot, double dt)
  {
    const auto going = (person.route[person.next].place - person.place).Normalized();
    const Vector2d way(robot.X() - person.place.X(), robot.Y() - person.place.Y());
    const double ahead = way.Dot(going);
    const double aside = way.X() * going.Y() - way.Y() * going.X();  // the robot is on the right
    Vector2d wanted;
    if (person.rest <= 0 && ahead > -kAside && ahead < kNotice && std::abs(aside) < kAside) {
      const double much = std::min(kDodge, kAside + 0.05 - std::abs(aside));
      const Vector2d left(-going.Y(), going.X());
      wanted = left * (aside > 0 ? much : -much);
    }
    const auto change = wanted - person.dodge;
    const double length = change.Length();
    if (length > 1e-6) {person.dodge += change * std::min(1.0, kSidestep * dt / length);}
  }

  static bool walks_into(const Person & before, const Person & now, const Pose3d & robot)
  {
    const Vector2d middle(robot.X(), robot.Y());
    const double distance = (now.place + now.dodge).Distance(middle);
    return distance < kBody && distance < (before.place + before.dodge).Distance(middle);
  }

  static bool blocked(const Person & person, const Pose3d & robot)
  {
    if (person.rest > 0) {return false;}
    const auto going = (person.route[person.next].place - person.place).Normalized();
    const auto here = person.place + person.dodge;
    const Vector2d way(robot.X() - here.X(), robot.Y() - here.Y());
    const double ahead = way.Dot(going);
    const double aside = way.X() * going.Y() - way.Y() * going.X();
    const double more = person.held > 0 ? kClear : 0;
    return ahead > 0 && ahead < kAhead + more && std::abs(aside) < kAside + more;
  }

  static void walk(Person & person, double dt)
  {
    if (person.rest > 0) {
      person.rest -= dt;
      return;
    }
    const auto way = person.route[person.next].place - person.place;
    const double distance = way.Length();
    if (distance > 1e-6) {
      gz::math::Angle off(std::atan2(way.Y(), way.X()) - person.heading);
      const double turn = off.Normalized().Radian();
      person.heading += std::clamp(turn, -kTurn * dt, kTurn * dt);
      if (std::abs(turn) > 1.2) {return;}  // Turn on the spot first.
    }
    const double step = std::min(person.speed * dt, distance);
    if (distance > 1e-6) {person.place += way / distance * step;}
    person.animation = std::fmod(person.animation + step / kStep * person.cycle, person.cycle);
    if (distance > step + 1e-6) {return;}

    person.rest = person.route[person.next].wait;
    person.next = following(person);
  }

  static void show(const Person & person, sim::EntityComponentManager & ecm)
  {
    set<components::TrajectoryPose>(
      person.entity, Pose3d(person.place.X() + person.dodge.X(), person.place.Y() + person.dodge.Y(), 0,
      0, 0, person.heading), ecm);
    set<components::AnimationTime>(
      person.entity, std::chrono::duration_cast<std::chrono::steady_clock::duration>(
        std::chrono::duration<double>(person.animation)), ecm);
  }

  void publish(const sim::UpdateInfo & info)
  {
    gz::msgs::Pose_V message;
    const auto stamp = std::chrono::duration_cast<std::chrono::nanoseconds>(info.simTime).count();
    message.mutable_header()->mutable_stamp()->set_sec(stamp / 1000000000);
    message.mutable_header()->mutable_stamp()->set_nsec(stamp % 1000000000);
    for (const auto & person : people_) {
      auto pose = message.add_pose();
      pose->set_name(person.name);
      pose->mutable_position()->set_x(person.place.X() + person.dodge.X());
      pose->mutable_position()->set_y(person.place.Y() + person.dodge.Y());
      // Not a height: 2 for somebody the robot made stop, 1 for somebody who stepped aside.
      pose->mutable_position()->set_z(
        person.held > 0 ? 2 : person.dodge.Length() > kDodge / 2 ? 1 : 0);
      pose->mutable_orientation()->set_z(std::sin(person.heading / 2));
      pose->mutable_orientation()->set_w(std::cos(person.heading / 2));
    }
    publisher_.Publish(message);
  }

  std::string robot_name_;
  sim::Entity robot_ = sim::kNullEntity;
  std::vector<Person> people_;
  double published_ = -1;
  gz::transport::Node node_;
  gz::transport::Node::Publisher publisher_;
};

}  // namespace

GZ_ADD_PLUGIN(People, sim::System, People::ISystemConfigure, People::ISystemPreUpdate)
GZ_ADD_PLUGIN_ALIAS(People, "courier::People")
