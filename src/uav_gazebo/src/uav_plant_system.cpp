// Battery and aerodynamic plant for the risk-aware return-to-home simulation.
//
// Runs inside the Gazebo physics loop, so the energy that a flight consumes
// follows from the rotor speeds that the flight actually needed:
//
//   P_electrical = sum_i(k_Q * omega_i^3) / efficiency + P_avionics
//
// Wind acts on the airframe as quadratic drag on the relative airspeed. When
// the battery is empty the motors are disabled and the vehicle falls.

#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include <gz/msgs/battery_state.pb.h>
#include <gz/msgs/boolean.pb.h>
#include <gz/msgs/vector3d.pb.h>

#include <gz/common/Console.hh>
#include <gz/math/Vector3.hh>
#include <gz/plugin/Register.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/JointVelocity.hh>
#include <gz/transport/Node.hh>

namespace uav_gazebo
{
class UavPlantSystem
  : public gz::sim::System,
    public gz::sim::ISystemConfigure,
    public gz::sim::ISystemPreUpdate
{
public:
  void Configure(
    const gz::sim::Entity & entity,
    const std::shared_ptr<const sdf::Element> & sdf,
    gz::sim::EntityComponentManager & ecm,
    gz::sim::EventManager &) override
  {
    this->model_ = gz::sim::Model(entity);
    if (!this->model_.Valid(ecm)) {
      gzerr << "UavPlantSystem must be attached to a model.\n";
      return;
    }

    this->capacity_wh_ = this->Positive(sdf, "capacity_wh", 10.0);
    this->health_ = std::clamp(sdf->Get<double>("health", 1.0).first, 0.05, 1.0);
    this->soc_ = std::clamp(sdf->Get<double>("initial_soc", 1.0).first, 0.0, 1.0);
    this->efficiency_ = std::clamp(sdf->Get<double>("efficiency", 0.85).first, 0.05, 1.0);
    this->avionics_w_ = std::max(0.0, sdf->Get<double>("avionics_w", 10.0).first);
    this->torque_coefficient_ = this->Positive(sdf, "torque_coefficient", 1.3677728e-7);
    this->rotor_slowdown_ = this->Positive(sdf, "rotor_velocity_slowdown", 10.0);
    this->drag_coefficient_ =
      std::max(0.0, sdf->Get<double>("drag_coefficient", 0.025).first);
    this->full_voltage_ = this->Positive(sdf, "full_voltage", 12.6);
    this->empty_voltage_ = this->Positive(sdf, "empty_voltage", 10.2);
    this->resistance_ohm_ =
      std::max(0.0, sdf->Get<double>("internal_resistance_ohm", 0.02).first);

    const auto link_name = sdf->Get<std::string>("link_name", "base_link").first;
    this->link_ = gz::sim::Link(this->model_.LinkByName(ecm, link_name));
    if (!this->link_.Valid(ecm)) {
      gzerr << "UavPlantSystem: link [" << link_name << "] not found.\n";
      return;
    }
    this->link_.EnableVelocityChecks(ecm, true);

    auto element = sdf->FindElement("rotor_joint");
    while (element) {
      const auto name = element->Get<std::string>();
      const auto joint = this->model_.JointByName(ecm, name);
      if (joint == gz::sim::kNullEntity) {
        gzerr << "UavPlantSystem: rotor joint [" << name << "] not found.\n";
        return;
      }
      if (!ecm.Component<gz::sim::components::JointVelocity>(joint)) {
        ecm.CreateComponent(joint, gz::sim::components::JointVelocity());
      }
      this->rotors_.push_back(joint);
      element = element->GetNextElement("rotor_joint");
    }
    if (this->rotors_.empty()) {
      gzerr << "UavPlantSystem: at least one <rotor_joint> is required.\n";
      return;
    }

    const auto wind_topic = sdf->Get<std::string>("wind_topic", "/uav/wind_truth").first;
    const auto battery_topic = sdf->Get<std::string>("battery_topic", "/uav/battery_raw").first;
    const auto request_topic =
      sdf->Get<std::string>("arm_request_topic", "/uav/motors_enable").first;
    const auto enable_topic = sdf->Get<std::string>("enable_topic", "/uav/motor_gate").first;

    this->battery_pub_ = this->node_.Advertise<gz::msgs::BatteryState>(battery_topic);
    this->enable_pub_ = this->node_.Advertise<gz::msgs::Boolean>(enable_topic);
    this->node_.Subscribe(wind_topic, &UavPlantSystem::OnWind, this);
    this->node_.Subscribe(request_topic, &UavPlantSystem::OnArmRequest, this);
    this->configured_ = true;
  }

  void PreUpdate(
    const gz::sim::UpdateInfo & info,
    gz::sim::EntityComponentManager & ecm) override
  {
    if (!this->configured_ || info.paused) {
      return;
    }
    const double dt = std::chrono::duration<double>(info.dt).count();
    if (dt <= 0.0) {
      return;
    }

    gz::math::Vector3d wind;
    bool requested = false;
    {
      std::lock_guard<std::mutex> lock(this->mutex_);
      wind = this->wind_;
      requested = this->arm_requested_;
    }

    const auto velocity = this->link_.WorldLinearVelocity(ecm);
    if (velocity) {
      const auto relative = wind - *velocity;
      this->link_.AddWorldForce(ecm, relative * (this->drag_coefficient_ * relative.Length()));
    }

    double mechanical_w = 0.0;
    for (const auto rotor : this->rotors_) {
      const auto * component = ecm.Component<gz::sim::components::JointVelocity>(rotor);
      if (component && !component->Data().empty()) {
        const double omega = std::abs(component->Data()[0]) * this->rotor_slowdown_;
        mechanical_w += this->torque_coefficient_ * omega * omega * omega;
      }
    }

    const double usable_wh = this->capacity_wh_ * this->health_;
    const bool powered = this->soc_ > 0.0;
    const double power_w =
      powered ? mechanical_w / this->efficiency_ + this->avionics_w_ : 0.0;
    this->soc_ = std::max(0.0, this->soc_ - power_w * dt / 3600.0 / usable_wh);

    this->since_publish_s_ += dt;
    if (this->since_publish_s_ < kPublishPeriodS) {
      return;
    }
    this->since_publish_s_ = 0.0;
    this->Publish(info, power_w, usable_wh);

    // The battery owns the final motor gate: an arm request cannot override an
    // empty pack.
    gz::msgs::Boolean enable;
    enable.set_data(requested && this->soc_ > 0.0);
    this->enable_pub_.Publish(enable);
  }

private:
  static constexpr double kPublishPeriodS = 0.1;

  static double Positive(
    const std::shared_ptr<const sdf::Element> & sdf, const std::string & key, double fallback)
  {
    const double value = sdf->Get<double>(key, fallback).first;
    if (!(value > 0.0)) {
      gzerr << "UavPlantSystem: <" << key << "> must be positive; using " << fallback << ".\n";
      return fallback;
    }
    return value;
  }

  void OnWind(const gz::msgs::Vector3d & msg)
  {
    if (!std::isfinite(msg.x()) || !std::isfinite(msg.y()) || !std::isfinite(msg.z())) {
      return;
    }
    std::lock_guard<std::mutex> lock(this->mutex_);
    this->wind_.Set(msg.x(), msg.y(), msg.z());
  }

  void OnArmRequest(const gz::msgs::Boolean & msg)
  {
    std::lock_guard<std::mutex> lock(this->mutex_);
    this->arm_requested_ = msg.data();
  }

  void Publish(const gz::sim::UpdateInfo & info, double power_w, double usable_wh)
  {
    const double open_circuit =
      this->empty_voltage_ + (this->full_voltage_ - this->empty_voltage_) * this->soc_;
    // Solve P = V * I with V = Voc - I * R for the smaller (stable) current.
    double current = 0.0;
    if (power_w > 0.0) {
      const double root =
        open_circuit * open_circuit - 4.0 * this->resistance_ohm_ * power_w;
      current = this->resistance_ohm_ > 0.0 && root > 0.0 ?
        (open_circuit - std::sqrt(root)) / (2.0 * this->resistance_ohm_) :
        power_w / open_circuit;
    }
    const double nominal_voltage = 0.5 * (this->full_voltage_ + this->empty_voltage_);

    gz::msgs::BatteryState msg;
    *msg.mutable_header()->mutable_stamp() = gz::msgs::Convert(info.simTime);
    msg.set_voltage(open_circuit - current * this->resistance_ohm_);
    msg.set_current(-current);  // Negative while discharging (ROS convention).
    msg.set_charge(this->soc_ * usable_wh / nominal_voltage);
    msg.set_capacity(usable_wh / nominal_voltage);
    msg.set_percentage(this->soc_);
    msg.set_power_supply_status(gz::msgs::BatteryState::DISCHARGING);
    this->battery_pub_.Publish(msg);
  }

  gz::sim::Model model_{gz::sim::kNullEntity};
  gz::sim::Link link_{gz::sim::kNullEntity};
  std::vector<gz::sim::Entity> rotors_;
  gz::transport::Node node_;
  gz::transport::Node::Publisher battery_pub_;
  gz::transport::Node::Publisher enable_pub_;

  std::mutex mutex_;
  gz::math::Vector3d wind_{0.0, 0.0, 0.0};
  bool arm_requested_{false};

  bool configured_{false};
  double soc_{1.0};
  double capacity_wh_{10.0};
  double health_{1.0};
  double efficiency_{0.85};
  double avionics_w_{10.0};
  double torque_coefficient_{0.0};
  double rotor_slowdown_{10.0};
  double drag_coefficient_{0.025};
  double full_voltage_{12.6};
  double empty_voltage_{10.2};
  double resistance_ohm_{0.02};
  double since_publish_s_{0.0};
};
}  // namespace uav_gazebo

GZ_ADD_PLUGIN(
  uav_gazebo::UavPlantSystem,
  gz::sim::System,
  uav_gazebo::UavPlantSystem::ISystemConfigure,
  uav_gazebo::UavPlantSystem::ISystemPreUpdate)
GZ_ADD_PLUGIN_ALIAS(uav_gazebo::UavPlantSystem, "uav_gazebo::UavPlantSystem")
