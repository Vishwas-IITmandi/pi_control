#include "pi_robot_firmware/pi_robot_hardware.hpp"

#include <chrono>
#include <cmath>
#include <limits>
#include <memory>
#include <vector>
#include <stdexcept>

#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "rclcpp/rclcpp.hpp"

namespace pi_robot_firmware
{
CallbackReturn PiRobotHardware::on_init(
  const hardware_interface::HardwareInfo & info)
{
  if (hardware_interface::SystemInterface::on_init(info) != CallbackReturn::SUCCESS)
  {
    return CallbackReturn::ERROR;
  }

  hw_states_.resize(info_.joints.size(), std::numeric_limits<double>::quiet_NaN());
  hw_commands_.resize(info_.joints.size(), std::numeric_limits<double>::quiet_NaN());

  return CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::StateInterface> PiRobotHardware::export_state_interfaces()
{
  std::vector<hardware_interface::StateInterface> state_interfaces;
  for (uint i = 0; i < info_.joints.size(); i++)
  {
    state_interfaces.emplace_back(hardware_interface::StateInterface(
      info_.joints[i].name, hardware_interface::HW_IF_VELOCITY, &hw_states_[i]));
  }

  return state_interfaces;
}

std::vector<hardware_interface::CommandInterface> PiRobotHardware::export_command_interfaces()
{
  std::vector<hardware_interface::CommandInterface> command_interfaces;
  for (uint i = 0; i < info_.joints.size(); i++)
  {
    command_interfaces.emplace_back(hardware_interface::CommandInterface(
      info_.joints[i].name, hardware_interface::HW_IF_VELOCITY, &hw_commands_[i]));
  }

  return command_interfaces;
}

CallbackReturn PiRobotHardware::on_activate(const rclcpp_lifecycle::State & /*previous_state*/)
{
  RCLCPP_INFO(rclcpp::get_logger("PiRobotHardware"), "Starting ...please wait...");

  if (gpioInitialise() < 0)
  {
    RCLCPP_FATAL(rclcpp::get_logger("PiRobotHardware"), "pigpio initialisation failed");
    return CallbackReturn::ERROR;
  }

  gpioSetMode(LEFT_RPWM, PI_OUTPUT);
  gpioSetMode(LEFT_LPWM, PI_OUTPUT);
  gpioSetMode(RIGHT_RPWM, PI_OUTPUT);
  gpioSetMode(RIGHT_LPWM, PI_OUTPUT);

  gpioSetPWMfrequency(LEFT_RPWM, 1000);
  gpioSetPWMfrequency(LEFT_LPWM, 1000);
  gpioSetPWMfrequency(RIGHT_RPWM, 1000);
  gpioSetPWMfrequency(RIGHT_LPWM, 1000);

  set_motor_speeds(0, 0);

  for (uint i = 0; i < hw_states_.size(); i++)
  {
    if (std::isnan(hw_states_[i]))
    {
      hw_states_[i] = 0;
      hw_commands_[i] = 0;
    }
  }

  RCLCPP_INFO(rclcpp::get_logger("PiRobotHardware"), "System Sucessfully started!");

  return CallbackReturn::SUCCESS;
}

CallbackReturn PiRobotHardware::on_deactivate(const rclcpp_lifecycle::State & /*previous_state*/)
{
  RCLCPP_INFO(rclcpp::get_logger("PiRobotHardware"), "Stopping ...please wait...");
  set_motor_speeds(0, 0);
  gpioTerminate();
  RCLCPP_INFO(rclcpp::get_logger("PiRobotHardware"), "System sucessfully stopped!");

  return CallbackReturn::SUCCESS;
}

hardware_interface::return_type PiRobotHardware::read(const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/)
{
  for (uint i = 0; i < hw_states_.size(); i++)
  {
    hw_states_[i] = hw_commands_[i];
  }
  return hardware_interface::return_type::OK;
}

hardware_interface::return_type PiRobotHardware::write(const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/)
{
    double left_vel_cmd = hw_commands_[0];
    double right_vel_cmd = hw_commands_[1];

    double left_speed = (left_vel_cmd / 5.0) * 255.0;
    double right_speed = (right_vel_cmd / 5.0) * 255.0;

    right_speed = -right_speed;

    left_speed = std::max(std::min(left_speed, 255.0), -255.0);
    right_speed = std::max(std::min(right_speed, 255.0), -255.0);

    set_motor_speeds(left_speed, right_speed);

    return hardware_interface::return_type::OK;
}

void PiRobotHardware::set_motor_speeds(double left_speed, double right_speed)
{
    if (left_speed > 0)
    {
        gpioPWM(LEFT_RPWM, static_cast<int>(left_speed));
        gpioPWM(LEFT_LPWM, 0);
    }
    else
    {
        gpioPWM(LEFT_RPWM, 0);
        gpioPWM(LEFT_LPWM, static_cast<int>(std::abs(left_speed)));
    }

    if (right_speed > 0)
    {
        gpioPWM(RIGHT_RPWM, static_cast<int>(right_speed));
        gpioPWM(RIGHT_LPWM, 0);
    }
    else
    {
        gpioPWM(RIGHT_RPWM, 0);
        gpioPWM(RIGHT_LPWM, static_cast<int>(std::abs(right_speed)));
    }
}

}  // namespace pi_robot_firmware

#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(
  pi_robot_firmware::PiRobotHardware, hardware_interface::SystemInterface)
