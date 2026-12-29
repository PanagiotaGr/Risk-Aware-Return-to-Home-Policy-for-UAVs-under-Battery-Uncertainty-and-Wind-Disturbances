// Moves a camera model so that it films another model from outside.
//
// Near <station>, and below <station_height>, the camera stands still on the
// ground and turns with the target, like a person filming the takeoff. Farther
// away it follows behind the target with a smooth lag. It only moves the
// camera and never touches the vehicle.

#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <optional>
#include <string>

#include <gz/common/Console.hh>
#include <gz/math/Pose3.hh>
#include <gz/plugin/Register.hh>
#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/System.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/Model.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/Pose.hh>

namespace uav_gazebo
{
class FollowCameraSystem
  : public gz::sim::System,
    public gz::sim::ISystemConfigure,
    public gz::sim::ISystemPreUpdate
{
public:
  void Configure(
    const gz::sim::Entity & entity,
    const std::shared_ptr<const sdf::Element> & sdf,
    gz::sim::EntityComponentManager &,
    gz::sim::EventManager &) override
  {
    this->camera_ = entity;
    this->target_name_ = sdf->Get<std::string>("target", "x500_0").first;
    this->distance_ = sdf->Get<double>("distance", 4.0).first;
    this->height_ = sdf->Get<double>("height", 1.25).first;
    this->side_ = sdf->Get<double>("side", 0.9).first;
    this->lag_s_ = std::max(0.05, sdf->Get<double>("lag_s", 0.9).first);
    this->station_ = sdf->Get<gz::math::Vector3d>("station", {4.6, -5.4, 1.5}).first;
    this->station_radius_ = sdf->Get<double>("station_radius", 25.0).first;
    this->station_height_ = sdf->Get<double>("station_height", 11.0).first;
  }

  void PreUpdate(
    const gz::sim::UpdateInfo & info, gz::sim::EntityComponentManager & ecm) override
  {
    if (this->target_ == gz::sim::kNullEntity) {
      this->target_ = ecm.EntityByComponents(
        gz::sim::components::Name(this->target_name_), gz::sim::components::Model());
      if (this->target_ == gz::sim::kNullEntity) {
        return;
      }
    }
    const double dt = std::chrono::duration<double>(info.dt).count();
    if (info.paused || dt <= 0.0) {
      return;
    }
    const auto position = gz::sim::worldPose(this->target_, ecm).Pos();
    if (!this->last_) {
      this->last_ = position;
      this->aim_ = position;
    }
    const auto velocity = (position - *this->last_) / dt;
    this->last_ = position;

    // Film along the direction of travel, turning slowly.
    this->velocity_ += (velocity - this->velocity_) * std::min(1.0, dt / 0.8);
    if (std::hypot(this->velocity_.X(), this->velocity_.Y()) > 1.0) {
      const double wanted = std::atan2(this->velocity_.Y(), this->velocity_.X());
      const double error =
        std::atan2(std::sin(wanted - this->heading_), std::cos(wanted - this->heading_));
      this->heading_ += error * std::min(1.0, dt / 1.8);
    }
    const gz::math::Vector3d forward(std::cos(this->heading_), std::sin(this->heading_), 0);
    const gz::math::Vector3d left(-forward.Y(), forward.X(), 0);
    const auto chase = position - forward * this->distance_ + left * this->side_ +
      gz::math::Vector3d(0, 0, this->height_);

    const double from_station =
      std::hypot(position.X() - this->station_.X(), position.Y() - this->station_.Y());
    // Hysteresis keeps the cut from flickering at the boundary.
    const double margin = this->at_station_ ? 1.15 : 1.0;
    const bool at_station = from_station < this->station_radius_ * margin &&
      position.Z() < this->station_height_ * margin;
    if (at_station) {
      this->eye_ = this->station_;
    } else if (this->at_station_ || !this->started_) {
      this->eye_ = chase;  // Cut, do not sweep across the scene.
    } else {
      // Lead by the lag so the distance does not grow with speed.
      const auto lead = chase + this->velocity_ * this->lag_s_;
      this->eye_ += (lead - this->eye_) * std::min(1.0, dt / this->lag_s_);
    }
    const double aim_lag = at_station ? 0.25 : 0.12;
    if (at_station != this->at_station_ || !this->started_) {
      this->aim_ = position;
    }
    this->aim_ += (position + this->velocity_ * aim_lag - this->aim_) *
      std::min(1.0, dt / aim_lag);
    this->at_station_ = at_station;
    this->started_ = true;

    const auto look = this->aim_ + forward * (at_station ? 0.0 : 1.5) - this->eye_;
    const double yaw = std::atan2(look.Y(), look.X());
    const double pitch = -std::atan2(look.Z(), std::hypot(look.X(), look.Y()));
    ecm.SetComponentData<gz::sim::components::Pose>(
      this->camera_, gz::math::Pose3d(this->eye_, gz::math::Quaterniond(0, pitch, yaw)));
    ecm.SetChanged(
      this->camera_, gz::sim::components::Pose::typeId, gz::sim::ComponentState::PeriodicChange);
  }

private:
  gz::sim::Entity camera_{gz::sim::kNullEntity};
  gz::sim::Entity target_{gz::sim::kNullEntity};
  std::string target_name_;
  std::optional<gz::math::Vector3d> last_;
  gz::math::Vector3d eye_, aim_, velocity_, station_;
  double heading_{1.5708};
  double distance_{4.0}, height_{1.25}, side_{0.9}, lag_s_{0.9};
  double station_radius_{25.0}, station_height_{11.0};
  bool at_station_{false};
  bool started_{false};
};
}  // namespace uav_gazebo

GZ_ADD_PLUGIN(
  uav_gazebo::FollowCameraSystem,
  gz::sim::System,
  uav_gazebo::FollowCameraSystem::ISystemConfigure,
  uav_gazebo::FollowCameraSystem::ISystemPreUpdate)
GZ_ADD_PLUGIN_ALIAS(uav_gazebo::FollowCameraSystem, "uav_gazebo::FollowCameraSystem")
