/**
 * @file actuator_system.cpp
 * @brief Implementation of the ActuatorSystem ros2_control plugin.
 */
#include "actuator_pid_control/actuator_system.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <set>

#include <hardware_interface/types/hardware_interface_type_values.hpp>
#include <pluginlib/class_list_macros.hpp>

#include "actuator_pid_control/mks_can_bus.hpp"
#include "actuator_pid_control/mks_protocol.hpp"
#include "actuator_pid_control/mock_bus.hpp"

namespace actuator_pid_control
{
namespace hi = hardware_interface;

namespace
{
constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();
constexpr double kRpmToRadPerSec = 2.0 * M_PI / 60.0;
/** @brief Extra stopping margin for the servo's speed-loop lag, as seconds at current speed. */
constexpr double kLimitLagS = 0.02;

/** @brief Parse "true"/"True"/"1" as true. */
bool to_bool(const std::string & s) { return s == "true" || s == "True" || s == "1"; }

/** @brief Read a joint parameter as double with a default. */
double joint_param(const hi::ComponentInfo & joint, const std::string & key, double fallback)
{
  const auto it = joint.parameters.find(key);
  return it == joint.parameters.end() ? fallback : std::stod(it->second);
}
}  // namespace

std::string ActuatorSystem::hw_param(const std::string & key, const std::string & fallback) const
{
  const auto & p = info_.hardware_parameters;
  const auto it = p.find(key);
  return it == p.end() ? fallback : it->second;
}

ActuatorSystem::CallbackReturn ActuatorSystem::on_init(
  const hi::HardwareComponentInterfaceParams & params)
{
  if (hi::SystemInterface::on_init(params) != CallbackReturn::SUCCESS)
  {
    return CallbackReturn::ERROR;
  }

  use_mock_ = to_bool(hw_param("use_mock_hardware", "false"));
  release_on_deactivate_ = to_bool(hw_param("release_on_deactivate", "false"));
  max_missed_reads_ = std::stoi(hw_param("max_missed_reads", "20"));

  const std::set<std::string> allowed_cmd{hi::HW_IF_POSITION, hi::HW_IF_VELOCITY};
  std::set<int> used_ids;

  for (const auto & joint : info_.joints)
  {
    JointConfig cfg;
    cfg.name = joint.name;
    if (joint.parameters.count("can_id") == 0 && !use_mock_)
    {
      RCLCPP_FATAL(get_logger(), "Joint '%s' is missing the 'can_id' parameter.", joint.name.c_str());
      return CallbackReturn::ERROR;
    }
    const int can_id = static_cast<int>(joint_param(joint, "can_id", 1));
    if (can_id < 1 || can_id > 0x7FF || !used_ids.insert(can_id).second)
    {
      RCLCPP_FATAL(get_logger(), "Joint '%s': can_id %d is out of range 1..2047 or duplicated.",
                   joint.name.c_str(), can_id);
      return CallbackReturn::ERROR;
    }
    cfg.can_id = static_cast<uint16_t>(can_id);
    cfg.gear_ratio = joint_param(joint, "gear_ratio", 1.0);
    cfg.counts_per_rev = joint_param(joint, "counts_per_rev", 16384.0);
    cfg.max_velocity = joint_param(joint, "max_velocity", 3.0);
    cfg.max_motor_rpm = joint_param(joint, "max_motor_rpm", 3000.0);
    cfg.acceleration = static_cast<uint8_t>(std::clamp(joint_param(joint, "acceleration", 0.0), 0.0, 255.0));
    cfg.position_offset = joint_param(joint, "position_offset", 0.0);
    cfg.min_position = joint_param(joint, "min_position", cfg.min_position);
    cfg.max_position = joint_param(joint, "max_position", cfg.max_position);
    if (cfg.min_position >= cfg.max_position)
    {
      RCLCPP_FATAL(get_logger(), "Joint '%s': min_position must be below max_position.",
                   joint.name.c_str());
      return CallbackReturn::ERROR;
    }
    if (const auto it = joint.parameters.find("invert_speed_direction"); it != joint.parameters.end())
    {
      cfg.invert_speed_direction = to_bool(it->second);
    }
    if (std::abs(cfg.gear_ratio) < 1e-9 || cfg.counts_per_rev <= 0.0)
    {
      RCLCPP_FATAL(get_logger(), "Joint '%s': gear_ratio must be non-zero and counts_per_rev > 0.",
                   joint.name.c_str());
      return CallbackReturn::ERROR;
    }

    for (const auto & ci : joint.command_interfaces)
    {
      if (allowed_cmd.count(ci.name) == 0)
      {
        RCLCPP_FATAL(get_logger(),
                     "Joint '%s': unsupported command interface '%s' (MKS servos accept "
                     "'position' and 'velocity' only).",
                     joint.name.c_str(), ci.name.c_str());
        return CallbackReturn::ERROR;
      }
    }

    JointInterfaces n;
    n.position = joint.name + "/" + hi::HW_IF_POSITION;
    n.velocity = joint.name + "/" + hi::HW_IF_VELOCITY;
    if (joint_state_interfaces_.count(n.position) == 0 ||
        joint_state_interfaces_.count(n.velocity) == 0)
    {
      RCLCPP_FATAL(get_logger(), "Joint '%s' must export 'position' and 'velocity' state interfaces.",
                   joint.name.c_str());
      return CallbackReturn::ERROR;
    }

    joints_.push_back(cfg);
    names_.push_back(n);
  }

  feedback_.assign(joints_.size(), JointFeedback{});
  modes_.assign(joints_.size(), CommandMode::kNone);
  commands_.assign(joints_.size(), kNaN);

  RCLCPP_INFO(get_logger(), "Initialized %zu joint(s), %s.", joints_.size(),
              use_mock_ ? "MOCK hardware" : ("MKS servos on " + hw_param("can_interface", "can0")).c_str());
  return CallbackReturn::SUCCESS;
}

ActuatorSystem::CallbackReturn ActuatorSystem::on_configure(const rclcpp_lifecycle::State &)
{
  if (use_mock_)
  {
    MockDynamics dyn;
    dyn.velocity_time_constant = std::stod(
      hw_param("mock_velocity_time_constant", std::to_string(dyn.velocity_time_constant)));
    dyn.speed_ratio = std::stod(hw_param("mock_speed_ratio", std::to_string(dyn.speed_ratio)));
    dyn.quantize = to_bool(hw_param("mock_quantize", "true"));
    bus_ = std::make_unique<MockBus>(joints_, dyn);
  }
  else
  {
    const std::string source = hw_param("velocity_source", "encoder");
    if (source != "encoder" && source != "speed_register")
    {
      RCLCPP_FATAL(get_logger(), "velocity_source must be 'encoder' or 'speed_register', got '%s'.",
                   source.c_str());
      return CallbackReturn::ERROR;
    }
    auto can_bus = std::make_unique<MksCanBus>(
      hw_param("can_interface", "can0"), joints_, std::stoll(hw_param("reply_timeout_us", "3000")),
      source == "encoder" ? VelocitySource::kEncoder : VelocitySource::kSpeedRegister,
      std::stod(hw_param("velocity_filter_hz", "30")), std::stoi(hw_param("refresh_cycles", "20")));
    if (!can_bus->open())
    {
      RCLCPP_FATAL(get_logger(), "Cannot open CAN: %s", can_bus->last_error().c_str());
      return CallbackReturn::ERROR;
    }
    bus_ = std::move(can_bus);
  }

  if (!bus_->read(0.0, feedback_) && !use_mock_)
  {
    RCLCPP_FATAL(get_logger(),
                 "No encoder reply from one or more servos. Check power, wiring, termination, "
                 "bitrate (must match the servo menu 'CanRate') and can_id.");
    bus_->close();
    bus_.reset();
    return CallbackReturn::ERROR;
  }
  publish_states();
  RCLCPP_INFO(get_logger(), "Configured.");
  return CallbackReturn::SUCCESS;
}

ActuatorSystem::CallbackReturn ActuatorSystem::on_cleanup(const rclcpp_lifecycle::State &)
{
  if (bus_)
  {
    bus_->close();
    bus_.reset();
  }
  return CallbackReturn::SUCCESS;
}

ActuatorSystem::CallbackReturn ActuatorSystem::on_activate(const rclcpp_lifecycle::State &)
{
  for (const auto & n : names_)
  {
    for (const auto * cmd : {&n.position, &n.velocity})
    {
      if (joint_command_interfaces_.count(*cmd) > 0)
      {
        set_command(*cmd, kNaN);
      }
    }
  }
  bus_->enable();
  missed_reads_ = 0;
  RCLCPP_INFO(get_logger(), "Activated: servos enabled.");
  return CallbackReturn::SUCCESS;
}

ActuatorSystem::CallbackReturn ActuatorSystem::on_deactivate(const rclcpp_lifecycle::State &)
{
  if (bus_)
  {
    bus_->stop(release_on_deactivate_);
  }
  RCLCPP_INFO(get_logger(), "Deactivated: servos stopped%s.",
              release_on_deactivate_ ? " and disabled" : " (holding)");
  return CallbackReturn::SUCCESS;
}

bool ActuatorSystem::compute_modes(const std::vector<std::string> & start_interfaces,
                                   const std::vector<std::string> & stop_interfaces,
                                   std::vector<CommandMode> & modes) const
{
  modes = modes_;
  std::vector<int> starts(joints_.size(), 0);

  for (std::size_t i = 0; i < joints_.size(); ++i)
  {
    const auto & n = names_[i];
    for (const auto & s : stop_interfaces)
    {
      if (s == n.position || s == n.velocity)
      {
        modes[i] = CommandMode::kNone;
      }
    }
    for (const auto & s : start_interfaces)
    {
      CommandMode m = CommandMode::kNone;
      if (s == n.position) m = CommandMode::kPosition;
      else if (s == n.velocity) m = CommandMode::kVelocity;
      else continue;

      if (++starts[i] > 1 || modes[i] != CommandMode::kNone)
      {
        RCLCPP_ERROR(get_logger(),
                     "Joint '%s': only one command interface can be active at a time.",
                     joints_[i].name.c_str());
        return false;
      }
      modes[i] = m;
    }
  }
  return true;
}

ActuatorSystem::return_type ActuatorSystem::prepare_command_mode_switch(
  const std::vector<std::string> & start_interfaces,
  const std::vector<std::string> & stop_interfaces)
{
  std::vector<CommandMode> modes;
  return compute_modes(start_interfaces, stop_interfaces, modes) ? return_type::OK
                                                                 : return_type::ERROR;
}

ActuatorSystem::return_type ActuatorSystem::perform_command_mode_switch(
  const std::vector<std::string> & start_interfaces,
  const std::vector<std::string> & stop_interfaces)
{
  std::vector<CommandMode> modes;
  if (!compute_modes(start_interfaces, stop_interfaces, modes))
  {
    return return_type::ERROR;
  }
  for (std::size_t i = 0; i < joints_.size(); ++i)
  {
    if (modes[i] != modes_[i])
    {
      commands_[i] = kNaN;
    }
  }
  modes_ = modes;
  return return_type::OK;
}

void ActuatorSystem::publish_states()
{
  for (std::size_t i = 0; i < joints_.size(); ++i)
  {
    set_state(names_[i].position, feedback_[i].position);
    set_state(names_[i].velocity, feedback_[i].velocity);
  }
}

ActuatorSystem::return_type ActuatorSystem::read(const rclcpp::Time &, const rclcpp::Duration & period)
{
  last_period_s_ = period.seconds() > 0.0 ? period.seconds() : last_period_s_;
  if (!bus_->read(period.seconds(), feedback_))
  {
    if (++missed_reads_ >= max_missed_reads_)
    {
      RCLCPP_ERROR(get_logger(), "%d consecutive reads without encoder reply. Stopping.",
                   missed_reads_);
      return return_type::ERROR;
    }
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000, "Servo reply timeout (%d in a row).",
                         missed_reads_);
  }
  else
  {
    missed_reads_ = 0;
  }
  publish_states();
  return return_type::OK;
}

void ActuatorSystem::apply_position_limits(std::size_t i)
{
  const auto & j = joints_[i];
  double & cmd = commands_[i];
  if (!std::isfinite(cmd))
  {
    return;
  }
  if (modes_[i] == CommandMode::kPosition)
  {
    cmd = std::clamp(cmd, j.min_position, j.max_position);
    return;
  }
  // Brake before the limit: the servo can only shed speed at its acceleration ramp, and
  // feedback arrives a cycle late. Allow at most the speed that can still stop in the
  // remaining distance, v <= sqrt(2 * a * d), with d reduced by the distance covered
  // during the delay and a derated by 20 %.
  const double pos = feedback_[i].position;
  const double speed = std::abs(feedback_[i].velocity);
  const double accel = 0.8 * mks::acceleration_rpm_per_s(j.acceleration) * kRpmToRadPerSec /
                       std::abs(j.gear_ratio);
  const double margin = speed * (2.0 * last_period_s_ + kLimitLagS);
  const bool outward = cmd > 0.0;
  const double distance = (outward ? j.max_position - pos : pos - j.min_position) - margin;
  const double allowed = distance > 0.0 ? std::sqrt(2.0 * accel * distance) : 0.0;
  if (std::abs(cmd) > allowed)
  {
    cmd = std::copysign(allowed, cmd);
    if (allowed == 0.0)
    {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000,
                           "Joint '%s' at position limit (%.3f rad): velocity command blocked.",
                           j.name.c_str(), pos);
    }
  }
}

ActuatorSystem::return_type ActuatorSystem::write(const rclcpp::Time &, const rclcpp::Duration &)
{
  for (std::size_t i = 0; i < joints_.size(); ++i)
  {
    switch (modes_[i])
    {
      case CommandMode::kPosition: commands_[i] = get_command<double>(names_[i].position); break;
      case CommandMode::kVelocity: commands_[i] = get_command<double>(names_[i].velocity); break;
      case CommandMode::kNone: commands_[i] = kNaN; break;
    }
    apply_position_limits(i);
  }
  bus_->write(modes_, commands_);
  return return_type::OK;
}

}  // namespace actuator_pid_control

PLUGINLIB_EXPORT_CLASS(actuator_pid_control::ActuatorSystem, hardware_interface::SystemInterface)
