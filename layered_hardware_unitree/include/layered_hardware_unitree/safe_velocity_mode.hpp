#ifndef LAYERED_HARDWARE_UNITREE_SAFE_VELOCITY_MODE_HPP
#define LAYERED_HARDWARE_UNITREE_SAFE_VELOCITY_MODE_HPP

#include <cmath>
#include <limits>
#include <memory>
#include <vector>

#include <layered_hardware_unitree/operating_mode_interface.hpp>
#include <layered_hardware_unitree/unitree_actuator_context.hpp>
#include <rclcpp/duration.hpp>
#include <rclcpp/time.hpp>
#include <unitree_actuator_sdk_ros/unitree_actuator_sdk_ros.hpp>

namespace layered_hardware_unitree {

class SafeVelocityMode : public OperatingModeInterface {
public:
  SafeVelocityMode(const std::shared_ptr<UnitreeActuatorContext> &context)
      : OperatingModeInterface("safe_velocity", context) {}

  virtual void starting() override {
    cmd_ = make_zero_command(uasr::MotorMode::FOC);
    data_ = uasr::MotorData{context_->motor_type, context_->id};
    cmd_.kd = 0.01F;
    context_->serial->send_recv(cmd_, &data_);
    pos_stamps_.clear();
    update_states();

    context_->vel_cmd = context_->vel;
    prev_vel_cmd_ = std::numeric_limits<double>::quiet_NaN();
    is_stopping_ = false;
  }

  virtual void read(const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/) override {
    // nothing to do because reading states from the actuator is actually performed in write().
    // this is because of limitation of unitree_sdk.
  }

  virtual void write(const rclcpp::Time &time, const rclcpp::Duration & /*period*/) override {
    bool is_limit = false;
    bool is_torque_limit = false;
    double vel_gain = !std::isnan(context_->vel_gain) ? context_->vel_gain : 0.;

    const double effort = std::abs(context_->eff);
    if (has_torque_limit() && !is_stopping_) {
      const double soft_limit = torque_soft_limit();
      const double hard_limit = torque_hard_limit();
      const double approx_torque =
          std::abs(compute_approximate_output_torque(0., command_velocity(), 0., 0., vel_gain));

      if (soft_limit < approx_torque && approx_torque != 0.) {
        vel_gain *= soft_limit / approx_torque;
        is_torque_limit = true;
      }

      if (soft_limit < effort && effort != 0.) {
        vel_gain *= soft_limit / effort;
        is_torque_limit = true;
      }

      if (hard_limit < effort) {
        set_velocity(0.);
        is_limit = true;
      }
    }

    if (has_temperature_limit() && context_->temperature_limit < context_->temperature) {
      set_velocity(0.);
      is_limit = true;
    }

    const bool do_write_vel = !std::isnan(context_->vel_cmd) &&
                              (context_->vel_cmd != prev_vel_cmd_ || is_torque_limit) && !is_limit;
    if (do_write_vel) {
      if (context_->vel_cmd == 0. && !is_stopping_) {
        set_position(context_->pos);
        is_stopping_ = true;
      } else {
        set_velocity(context_->vel_cmd, vel_gain);
        is_stopping_ = false;
      }
    }

    context_->serial->send_recv(cmd_, &data_);
    update_states(time);
    prev_vel_cmd_ = context_->vel_cmd;
  }

  virtual void stopping() override {
    cmd_ = make_zero_command(uasr::MotorMode::FOC);
    context_->serial->send_recv(cmd_, &data_);
  }

private:
  struct PosStamp {
    double pos;
    rclcpp::Time stamp;
  };

  uasr::MotorCmd make_zero_command(const uasr::MotorMode mode) const {
    return uasr::MotorCmd{context_->motor_type, context_->id, mode};
  }

  void set_cmd_zero() {
    cmd_.kp = 0.;
    cmd_.kd = 0.;
    cmd_.q = 0.;
    cmd_.dq = 0.;
    cmd_.tau = 0.;
  }

  void set_position(const double pos) {
    set_cmd_zero();
    cmd_.kp = !std::isnan(context_->pos_gain) ? context_->pos_gain : 0.;
    cmd_.q = !std::isnan(pos) ? pos : 0.;
  }

  void set_velocity(const double vel) { set_velocity(vel, context_->vel_gain); }

  void set_velocity(const double vel, const double vel_gain) {
    set_cmd_zero();
    cmd_.kd = !std::isnan(vel_gain) ? vel_gain : 0.;
    cmd_.dq = !std::isnan(vel) ? vel : 0.;
  }

  bool has_temperature_limit() const { return context_->temperature_limit != 0.; }

  bool has_torque_limit() const { return context_->torque_limits.size() > 1; }

  double torque_soft_limit() const { return context_->torque_limits.front(); }

  double torque_hard_limit() const { return context_->torque_limits.back(); }

  double command_velocity() const {
    return !std::isnan(context_->vel_cmd) ? context_->vel_cmd : 0.;
  }

  double compute_approximate_output_torque(const double pos_cmd, const double vel_cmd,
                                           const double eff_cmd, const double pos_gain,
                                           const double vel_gain) const {
    const double ratio = uasr::query_gear_ratio(context_->motor_type);
    if (ratio == 0.) {
      return eff_cmd;
    }

    const double rotor_pos_torque = pos_gain * (pos_cmd * ratio - data_.q * ratio);
    const double rotor_vel_torque = vel_gain * (vel_cmd * ratio - data_.dq * ratio);
    const double rotor_eff_torque = eff_cmd / ratio;
    return (rotor_eff_torque + rotor_vel_torque + rotor_pos_torque) * ratio;
  }

  void update_states() {
    context_->pos = data_.q;
    context_->vel = data_.dq;
    context_->eff = data_.tau;
    context_->temperature = data_.temp;
  }

  void update_states(const rclcpp::Time &time) {
    context_->pos = data_.q;
    pos_stamps_.push_back({context_->pos, time});
    if (pos_stamps_.size() > 1 &&
        (pos_stamps_.back().stamp - pos_stamps_.front().stamp).seconds() > 0.01) {
      context_->vel = (pos_stamps_.back().pos - pos_stamps_.front().pos) /
                      (pos_stamps_.back().stamp - pos_stamps_.front().stamp).seconds();
      pos_stamps_.erase(pos_stamps_.begin());
    } else if (pos_stamps_.size() <= 1) {
      context_->vel = data_.dq;
    }
    context_->eff = data_.tau;
    context_->temperature = data_.temp;
  }

  uasr::MotorCmd cmd_{uasr::MotorType::A1, 0, uasr::MotorMode::FOC};
  uasr::MotorData data_{uasr::MotorType::A1, 0};
  double prev_vel_cmd_ = std::numeric_limits<double>::quiet_NaN();
  bool is_stopping_ = false;
  std::vector<PosStamp> pos_stamps_;
};

} // namespace layered_hardware_unitree

#endif
