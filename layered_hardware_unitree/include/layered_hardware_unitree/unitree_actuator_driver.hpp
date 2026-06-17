#ifndef LAYERED_HARDWARE_UNITREE_UNITREE_ACTUATOR_DRIVER_HPP
#define LAYERED_HARDWARE_UNITREE_UNITREE_ACTUATOR_DRIVER_HPP

#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include <hardware_interface/handle.hpp> // for hi::{State,Command}Interface
#include <hardware_interface/types/hardware_interface_type_values.hpp>
#include <layered_hardware/string_registry.hpp>
#include <layered_hardware_unitree/brake_mode.hpp>
#include <layered_hardware_unitree/common_namespaces.hpp>
#include <layered_hardware_unitree/logging_utils.hpp>
#include <layered_hardware_unitree/operating_mode_interface.hpp>
#include <layered_hardware_unitree/position_mode.hpp>
#include <layered_hardware_unitree/safe_velocity_mode.hpp>
#include <layered_hardware_unitree/torque_mode.hpp>
#include <layered_hardware_unitree/unitree_actuator_context.hpp>
#include <layered_hardware_unitree/velocity_mode.hpp>
#include <rclcpp/duration.hpp>
#include <rclcpp/time.hpp>
#include <unitree_actuator_sdk_ros/unitree_actuator_sdk_ros.hpp>

#include <yaml-cpp/yaml.h>

namespace layered_hardware_unitree {

class UnitreeActuatorDriver {
public:
  UnitreeActuatorDriver(const std::string &name, const YAML::Node &params,
                        const std::shared_ptr<uasr::SerialPort> &serial) {
    // parse parameters for this actuator
    unsigned char id;
    std::string motor_type_str;
    double pos_gain, vel_gain, temperature_limit;
    std::vector<double> torque_limits;
    std::vector<std::string> mapped_mode_names;
    try {
      id = static_cast<unsigned char>(params["id"].as<int>());
      motor_type_str = params["motor_type"].as<std::string>();
      pos_gain = params["pos_gain"].as<double>(0.1);
      vel_gain = params["vel_gain"].as<double>(0.05);
      temperature_limit = params["temperature_limit"].as<double>(0.0);
      torque_limits = parse_torque_limits(params["torque_limits"]);
      for (const auto &iface_mode_name_pair : params["operating_mode_map"]) {
        bound_interfaces_.emplace_back(iface_mode_name_pair.first.as<std::string>());
        mapped_mode_names.emplace_back(iface_mode_name_pair.second.as<std::string>());
      }
    } catch (const std::exception &error) {
      throw std::runtime_error("Failed to parse parameters for \"" + name +
                               "\" actuator: " + error.what());
    }

    // validate motor type
    uasr::MotorType motor_type;
    try {
      motor_type = uasr::to_motor_type(motor_type_str);
    } catch (const std::runtime_error &error) {
      throw std::runtime_error("Invalid value of \"motor_type\" parameter for \"" + name +
                               "\" actuator: " + error.what());
    }

    // allocate data structure
    context_.reset(new UnitreeActuatorContext{name, serial, id, motor_type, pos_gain, vel_gain,
                                              temperature_limit, torque_limits});

    // make operating mode map from interface name to unitree's operating mode
    for (const auto &mode_name : mapped_mode_names) {
      try {
        mapped_modes_.emplace_back(make_operating_mode(mode_name));
      } catch (const std::runtime_error &error) {
        throw std::runtime_error("Invalid value in \"operating_mode_map\" parameter for " +
                                 get_display_name(*context_) + ": " + error.what());
      }
    }
  }

  virtual ~UnitreeActuatorDriver() {
    // finalize the present mode
    switch_operating_modes(/* new_mode = */ nullptr);
  }

  std::vector<hi::StateInterface> export_state_interfaces() {
    // export reference to actuator states owned by this actuator
    std::vector<hi::StateInterface> ifaces;
    ifaces.emplace_back(context_->name, hi::HW_IF_POSITION, &context_->pos);
    ifaces.emplace_back(context_->name, hi::HW_IF_VELOCITY, &context_->vel);
    ifaces.emplace_back(context_->name, hi::HW_IF_EFFORT, &context_->eff);
    ifaces.emplace_back(context_->name, "temperature", &context_->temperature);
    return ifaces;
  }

  std::vector<hi::CommandInterface> export_command_interfaces() {
    // export reference to actuator commands owned by this actuator
    std::vector<hi::CommandInterface> ifaces;
    ifaces.emplace_back(context_->name, hi::HW_IF_POSITION, &context_->pos_cmd);
    ifaces.emplace_back(context_->name, hi::HW_IF_VELOCITY, &context_->vel_cmd);
    ifaces.emplace_back(context_->name, hi::HW_IF_EFFORT, &context_->eff_cmd);
    return ifaces;
  }

  hi::return_type prepare_command_mode_switch(const lh::StringRegistry &active_interfaces) {
    // check how many interfaces associated with actuator command mode are active
    const std::vector<std::size_t> active_bound_ifaces = active_interfaces.find(bound_interfaces_);
    if (active_bound_ifaces.size() <= 1) {
      return hi::return_type::OK;
    } else { // active_bound_ifaces.size() >= 2
      lhu_error("UnitreeActuatorDriver::prepare_command_mode_switch(): "
                "Reject mode switching of %s because %zd bound interfaces are about to be active",
                get_display_name(*context_), active_bound_ifaces.size());
      return hi::return_type::ERROR;
    }
  }

  hi::return_type perform_command_mode_switch(const lh::StringRegistry &active_interfaces) {
    // check how many interfaces associated with actuator command mode are active
    const std::vector<std::size_t> active_bound_ifaces = active_interfaces.find(bound_interfaces_);
    if (active_bound_ifaces.size() >= 2) {
      lhu_error("UnitreeActuatorDriver::perform_command_mode_switch(): "
                "Could not switch mode of %s because %zd bound interfaces are active",
                get_display_name(*context_), bound_interfaces_.size());
      return hi::return_type::ERROR;
    }

    // switch to actuator command mode associated with active bound interface
    if (!active_bound_ifaces.empty()) { // active_bound_ifaces.size() == 1
      switch_operating_modes(mapped_modes_[active_bound_ifaces.front()]);
    } else { // active_bound_ifaces.size() == 0
      switch_operating_modes(nullptr);
    }
    return hi::return_type::OK;
  }

  hi::return_type read(const rclcpp::Time &time, const rclcpp::Duration &period) {
    if (present_mode_) {
      present_mode_->read(time, period);
    }
    return hi::return_type::OK; // TODO: return result of read
  }

  hi::return_type write(const rclcpp::Time &time, const rclcpp::Duration &period) {
    if (present_mode_) {
      present_mode_->write(time, period);
    }
    return hi::return_type::OK; // TODO: return result of write
  }

private:
  static std::vector<double> parse_torque_limits(const YAML::Node &limits_node) {
    if (!limits_node) {
      return {};
    }

    std::vector<double> torque_limits;
    if (limits_node.IsSequence()) {
      torque_limits = limits_node.as<std::vector<double>>();
    } else if (limits_node.IsMap()) {
      if (!limits_node["soft"] || !limits_node["hard"]) {
        throw std::runtime_error("\"torque_limits\" map requires \"soft\" and \"hard\" entries");
      }
      torque_limits = {limits_node["soft"].as<double>(), limits_node["hard"].as<double>()};
    } else {
      throw std::runtime_error("\"torque_limits\" must be a sequence or a map");
    }

    validate_torque_limits(torque_limits);
    return torque_limits;
  }

  static void validate_torque_limits(const std::vector<double> &torque_limits) {
    for (std::size_t i = 1; i < torque_limits.size(); ++i) {
      if (torque_limits[i] <= torque_limits[i - 1]) {
        throw std::runtime_error("\"torque_limits\" must be strictly increasing");
      }
    }
  }

  std::shared_ptr<OperatingModeInterface> make_operating_mode(const std::string &mode_str) const {
    if (mode_str == "brake") {
      return std::make_shared<BrakeMode>(context_);
    } else if (mode_str == "position") {
      return std::make_shared<PositionMode>(context_);
    } else if (mode_str == "velocity") {
      return std::make_shared<VelocityMode>(context_);
    } else if (mode_str == "torque") {
      return std::make_shared<TorqueMode>(context_);
    } else if (mode_str == "safe_velocity") {
      return std::make_shared<SafeVelocityMode>(context_);
    } else {
      throw std::runtime_error("Unknown operating mode name \"" + mode_str + "\" for " +
                               get_display_name(*context_));
    }
  }

  void switch_operating_modes(const std::shared_ptr<OperatingModeInterface> &new_mode) {
    // do nothing if no mode switch is requested
    if (present_mode_ == new_mode) {
      return;
    }
    // stop present mode
    if (present_mode_) {
      lhu_info(
          "UnitreeActuatorDriver::switch_operating_modes(): Stopping \"%s\" operating mode for %s",
          present_mode_->get_name(), get_display_name(*context_));
      present_mode_->stopping();
      present_mode_.reset();
    }
    // start new mode
    if (new_mode) {
      lhu_info(
          "UnitreeActuatorDriver::switch_operating_modes(): Starting \"%s\" operating mode for %s",
          new_mode->get_name(), get_display_name(*context_));
      new_mode->starting();
      present_mode_ = new_mode;
    }
  }

private:
  std::shared_ptr<UnitreeActuatorContext> context_;

  // present operating mode
  std::shared_ptr<OperatingModeInterface> present_mode_;
  // map from command interface to operating mode
  // (i.e. mapped_modes_[i] is associated with bound_interfaces_[i])
  std::vector<std::string> bound_interfaces_;
  std::vector<std::shared_ptr<OperatingModeInterface>> mapped_modes_;
};

} // namespace layered_hardware_unitree

#endif
