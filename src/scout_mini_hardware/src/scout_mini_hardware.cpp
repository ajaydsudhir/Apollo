// Copyright (c) 2023, ROAS Inc.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.


#include <array>
#include <bitset>
#include <cmath>
#include <limits>
#include <cstdint>

#include "scout_mini_hardware/scout_mini_hardware.hpp"

namespace scout_mini_hardware
{
namespace
{
constexpr uint32_t kEnableId = 0x421;
constexpr uint32_t kCommandId = 0x111;
constexpr uint32_t kLightCommandId = 0x121;
constexpr std::array<size_t, 4> kWheelFromCanOffset = { 2, 0, 1, 3 };  // FR, FL, RL, RR -> joint index

rclcpp::Logger logger()
{
  return rclcpp::get_logger("ScoutMiniHardware");
}

drivers::socketcan::CanId standardId(uint32_t id)
{
  return drivers::socketcan::CanId(id, 0, drivers::socketcan::FrameType::DATA, drivers::socketcan::StandardFrame);
}

// Big-endian 16-bit helpers used by the Scout CAN protocol.
uint16_t readU16(const uint8_t* d)
{
  return static_cast<uint16_t>((d[0] << 8) | d[1]);
}

int16_t readI16(const uint8_t* d)
{
  return static_cast<int16_t>(readU16(d));
}

void writeI16(uint8_t* d, double value)
{
  const auto raw = static_cast<uint16_t>(static_cast<int16_t>(value));
  d[0] = static_cast<uint8_t>(raw >> 8);
  d[1] = static_cast<uint8_t>(raw & 0xFF);
}

template <typename Publisher>
void publishIfUnlocked(const Publisher& publisher)
{
  if (publisher->trylock())
  {
    publisher->msg_.header.stamp = rclcpp::Clock().now();
    publisher->unlockAndPublish();
  }
}
}  // namespace

ScoutMiniHardware::~ScoutMiniHardware()
{
  running_ = false;
  if (receiver_thread_ && receiver_thread_->joinable())
  {
    receiver_thread_->join();
  }
}

hardware_interface::CallbackReturn ScoutMiniHardware::on_init(const hardware_interface::HardwareInfo& info)
{
  if (hardware_interface::SystemInterface::on_init(info) != CallbackReturn::SUCCESS)
  {
    return CallbackReturn::ERROR;
  }

  interface_ = info_.hardware_parameters["interface"];
  wheel_radius_ = std::stod(info_.hardware_parameters["wheel_radius"]);
  wheel_separation_ = std::stod(info_.hardware_parameters["wheel_separation"]);
  timeout_ns_ = std::chrono::milliseconds(10);
  interval_ns_ = std::chrono::milliseconds(10);

  const auto nan = std::numeric_limits<double>::quiet_NaN();
  hw_commands_.resize(info_.joints.size(), nan);
  hw_positions_.resize(info_.joints.size(), nan);
  hw_velocities_.resize(info_.joints.size(), nan);
  hw_efforts_.resize(info_.joints.size(), nan);

  for (const auto& joint : info_.joints)
  {
    const bool valid = joint.command_interfaces.size() == 1 &&
                       joint.command_interfaces[0].name == hardware_interface::HW_IF_VELOCITY &&
                       joint.state_interfaces.size() == 3 &&
                       joint.state_interfaces[0].name == hardware_interface::HW_IF_POSITION &&
                       joint.state_interfaces[1].name == hardware_interface::HW_IF_VELOCITY;
    if (!valid)
    {
      RCLCPP_FATAL(logger(), "Joint '%s' needs one velocity command and position/velocity/effort states.",
                   joint.name.c_str());
      return CallbackReturn::ERROR;
    }
  }

  node_ = std::make_shared<rclcpp::Node>("scout_mini_hardware_node");
  pub_driver_state_ = node_->create_publisher<scout_mini_msgs::msg::DriverState>("scout_mini/driver_state", 1);
  pub_light_state_ = node_->create_publisher<scout_mini_msgs::msg::LightState>("scout_mini/light_state", 1);
  pub_motor_state_ = node_->create_publisher<scout_mini_msgs::msg::MotorState>("scout_mini/motor_state", 1);
  pub_robot_state_ = node_->create_publisher<scout_mini_msgs::msg::RobotState>("scout_mini/robot_state", 1);
  rp_driver_state_ = std::make_shared<realtime_tools::RealtimePublisher<scout_mini_msgs::msg::DriverState>>(
      pub_driver_state_);
  rp_light_state_ = std::make_shared<realtime_tools::RealtimePublisher<scout_mini_msgs::msg::LightState>>(
      pub_light_state_);
  rp_motor_state_ = std::make_shared<realtime_tools::RealtimePublisher<scout_mini_msgs::msg::MotorState>>(
      pub_motor_state_);
  rp_robot_state_ = std::make_shared<realtime_tools::RealtimePublisher<scout_mini_msgs::msg::RobotState>>(
      pub_robot_state_);
  sub_led_cmd_ = node_->create_subscription<scout_mini_msgs::msg::LightCommand>(
      "scout_mini/light/command", rclcpp::QoS(10),
      [this](const scout_mini_msgs::msg::LightCommand::SharedPtr msg) { sendLightCommand(msg); });

  try
  {
    receiver_ = std::make_unique<drivers::socketcan::SocketCanReceiver>(interface_, false);
    receiver_->SetCanFilters(drivers::socketcan::SocketCanReceiver::CanFilterList("0:0"));
    sender_ = std::make_unique<drivers::socketcan::SocketCanSender>(interface_, false);
  }
  catch (const std::exception& ex)
  {
    RCLCPP_FATAL(logger(), "Error opening CAN interface %s: %s", interface_.c_str(), ex.what());
    return CallbackReturn::ERROR;
  }

  running_ = true;
  receiver_thread_ = std::make_unique<std::thread>(&ScoutMiniHardware::receive, this);
  return CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::StateInterface> ScoutMiniHardware::export_state_interfaces()
{
  std::vector<hardware_interface::StateInterface> interfaces;
  for (size_t i = 0; i < info_.joints.size(); i++)
  {
    const auto& name = info_.joints[i].name;
    interfaces.emplace_back(name, hardware_interface::HW_IF_POSITION, &hw_positions_[i]);
    interfaces.emplace_back(name, hardware_interface::HW_IF_VELOCITY, &hw_velocities_[i]);
    interfaces.emplace_back(name, hardware_interface::HW_IF_EFFORT, &hw_efforts_[i]);
  }
  return interfaces;
}

std::vector<hardware_interface::CommandInterface> ScoutMiniHardware::export_command_interfaces()
{
  std::vector<hardware_interface::CommandInterface> interfaces;
  for (size_t i = 0; i < info_.joints.size(); i++)
  {
    interfaces.emplace_back(info_.joints[i].name, hardware_interface::HW_IF_VELOCITY, &hw_commands_[i]);
  }
  return interfaces;
}

hardware_interface::CallbackReturn ScoutMiniHardware::on_activate(const rclcpp_lifecycle::State& /*previous*/)
{
  for (size_t i = 0; i < hw_positions_.size(); i++)
  {
    if (std::isnan(hw_positions_[i]))
    {
      hw_commands_[i] = 0.0;
      hw_positions_[i] = 0.0;
      hw_velocities_[i] = 0.0;
      hw_efforts_[i] = 0.0;
    }
  }

  rp_light_state_->msg_.mode = "NONE";
  rp_motor_state_->msg_.name = { "front_left_wheel_joint", "front_right_wheel_joint", "rear_left_wheel_joint",
                                 "rear_right_wheel_joint" };
  rp_robot_state_->msg_.robot = "scout_mini";

  return sendFrame(kEnableId, { 0x01 }) ? CallbackReturn::SUCCESS : CallbackReturn::ERROR;
}

hardware_interface::CallbackReturn ScoutMiniHardware::on_deactivate(const rclcpp_lifecycle::State& /*previous*/)
{
  return sendFrame(kEnableId, { 0x00 }) ? CallbackReturn::SUCCESS : CallbackReturn::ERROR;
}

hardware_interface::return_type ScoutMiniHardware::read(const rclcpp::Time& /*time*/, const rclcpp::Duration& period)
{
  auto& motors = rp_motor_state_->msg_;
  for (size_t i = 0; i < hw_positions_.size(); i++)
  {
    motors.position[i] += motors.velocity[i] * period.seconds();
    hw_positions_[i] = motors.position[i];
    hw_velocities_[i] = motors.velocity[i];
    hw_efforts_[i] = motors.current[i];
  }

  publishIfUnlocked(rp_driver_state_);
  publishIfUnlocked(rp_light_state_);
  publishIfUnlocked(rp_motor_state_);
  publishIfUnlocked(rp_robot_state_);
  return hardware_interface::return_type::OK;
}

hardware_interface::return_type ScoutMiniHardware::write(const rclcpp::Time& /*time*/,
                                                         const rclcpp::Duration& /*period*/)
{
  // Joint order is front_left, rear_left, front_right, rear_right.
  const double left_vel = (hw_commands_[0] + hw_commands_[1]) * 0.5 * wheel_radius_;
  const double right_vel = (hw_commands_[2] + hw_commands_[3]) * 0.5 * wheel_radius_;
  const double linear = (left_vel + right_vel) * 0.5;
  const double angular = (right_vel - left_vel) / wheel_separation_;

  // Linear and angular speed in mm/s and mrad/s, as signed big-endian int16.
  std::array<uint8_t, 8> frame{};
  writeI16(frame.data(), linear * 1000.0);
  writeI16(frame.data() + 2, angular * 1000.0);
  return sendFrame(kCommandId, frame) ? hardware_interface::return_type::OK : hardware_interface::return_type::ERROR;
}

void ScoutMiniHardware::receive()
{
  can_msgs::msg::Frame frame(rosidl_runtime_cpp::MessageInitialization::ZERO);

  while (running_ && rclcpp::ok())
  {
    rclcpp::spin_some(node_);

    try
    {
      const uint32_t id = receiver_->receive(frame.data.data(), interval_ns_).identifier();
      decode(id, frame.data.data());
    }
    catch (const std::exception&)
    {
      // Timeouts are expected when the bus is quiet.
    }
  }
}

void ScoutMiniHardware::decode(uint32_t id, const uint8_t* data)
{
  if (id >= 0x251 && id <= 0x254)
  {
    motorState(kWheelFromCanOffset[id - 0x251], data);
  }
  else if (id >= 0x261 && id <= 0x264)
  {
    driverState(kWheelFromCanOffset[id - 0x261], data);
  }
  else if (id == 0x211)
  {
    robotState(data);
  }
  else if (id == 0x221)
  {
    velocity(data);
  }
  else if (id == 0x231)
  {
    lightState(data);
  }
}

void ScoutMiniHardware::robotState(const uint8_t* data)
{
  auto& robot = rp_robot_state_->msg_;
  if (data[0] == 0x00)
  {
    robot.normal_state = true;
  }
  else if (data[0] == 0x02)
  {
    robot.normal_state = false;
  }

  switch (data[1])
  {
    case 0x00: robot.control_mode = "IDLE"; break;
    case 0x01: robot.control_mode = "CAN"; break;
    case 0x03: robot.control_mode = "REMOTE"; break;
    default: robot.control_mode = "NONE"; break;
  }

  robot.battery_voltage = readI16(data + 2) / 10.0;

  const std::bitset<8> flags(data[5]);
  robot.fault_state.battery_under_voltage_failure = flags[0];
  robot.fault_state.battery_under_voltage_alarm = flags[1];
  robot.fault_state.loss_remote_control = flags[2];

  auto& comm = rp_driver_state_->msg_.communication_failure;
  comm[2] = flags[3];
  comm[0] = flags[4];
  comm[1] = flags[5];
  comm[3] = flags[6];
}

void ScoutMiniHardware::motorState(size_t index, const uint8_t* data)
{
  rp_motor_state_->msg_.current[index] = readU16(data + 2) / 10.0;
}

void ScoutMiniHardware::driverState(size_t index, const uint8_t* data)
{
  auto& motor = rp_motor_state_->msg_;
  auto& driver = rp_driver_state_->msg_;
  const std::bitset<8> flags(data[5]);

  motor.temperature[index] = static_cast<int16_t>(data[4]);
  driver.driver_voltage[index] = readU16(data) / 10.0;
  driver.driver_temperature[index] = readI16(data + 2);
  driver.low_supply_voltage[index] = flags[0];
  driver.motor_over_temperature[index] = flags[1];
  driver.driver_over_current[index] = flags[2];
  driver.driver_over_temperature[index] = flags[3];
}

void ScoutMiniHardware::lightState(const uint8_t* data)
{
  static const std::array<const char*, 4> kModes = { "NC", "NO", "BL", "CUSTOM" };
  auto& light = rp_light_state_->msg_;
  light.control_enable = data[0];
  light.mode = data[1] < kModes.size() ? kModes[data[1]] : "NONE";
  light.brightness = data[2];
}

void ScoutMiniHardware::velocity(const uint8_t* data)
{
  const double linear = readI16(data) / 1000.0;
  const double angular = readI16(data + 2) / 1000.0;

  const double left = (linear - angular * wheel_separation_ * 0.5) / wheel_radius_;
  const double right = (linear + angular * wheel_separation_ * 0.5) / wheel_radius_;

  auto& motor = rp_motor_state_->msg_;
  motor.velocity[0] = left;
  motor.velocity[1] = left;
  motor.velocity[2] = right;
  motor.velocity[3] = right;
}

void ScoutMiniHardware::sendLightCommand(const scout_mini_msgs::msg::LightCommand::SharedPtr& msg)
{
  sendFrame(kLightCommandId, { 0x01, msg->mode, msg->brightness, 0, 0, 0, 0, 0 });
}

bool ScoutMiniHardware::sendFrame(uint32_t id, const std::array<uint8_t, 8>& data)
{
  try
  {
    sender_->send(data.data(), 8, standardId(id), timeout_ns_);
    return true;
  }
  catch (const std::exception& ex)
  {
    static rclcpp::Clock clock(RCL_STEADY_TIME);
    RCLCPP_WARN_THROTTLE(logger(), clock, 1000, "Failed to send CAN frame 0x%X on %s: %s", id, interface_.c_str(),
                         ex.what());
    return false;
  }
}

}  // namespace scout_mini_hardware

#include "pluginlib/class_list_macros.hpp"

PLUGINLIB_EXPORT_CLASS(scout_mini_hardware::ScoutMiniHardware, hardware_interface::SystemInterface)
