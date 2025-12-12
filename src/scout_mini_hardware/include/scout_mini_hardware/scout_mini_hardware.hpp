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


#ifndef SCOUT_MINI_HARDWARE__SCOUT_MINI_HARDWARE_HPP_
#define SCOUT_MINI_HARDWARE__SCOUT_MINI_HARDWARE_HPP_

#include <array>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/state.hpp"
#include "hardware_interface/handle.hpp"
#include "hardware_interface/hardware_info.hpp"
#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"
#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "can_msgs/msg/frame.hpp"
#include "realtime_tools/realtime_publisher.hpp"
#include "ros2_socketcan/socket_can_receiver.hpp"
#include "ros2_socketcan/socket_can_sender.hpp"
#include "scout_mini_msgs/msg/driver_state.hpp"
#include "scout_mini_msgs/msg/light_command.hpp"
#include "scout_mini_msgs/msg/light_state.hpp"
#include "scout_mini_msgs/msg/motor_state.hpp"
#include "scout_mini_msgs/msg/robot_state.hpp"
#include "scout_mini_hardware/visibility_control.h"

namespace scout_mini_hardware
{
class ScoutMiniHardware : public hardware_interface::SystemInterface
{
public:
  RCLCPP_SHARED_PTR_DEFINITIONS(ScoutMiniHardware)

  ~ScoutMiniHardware();

  SCOUT_MINI_HARDWARE_PUBLIC
  hardware_interface::CallbackReturn on_init(const hardware_interface::HardwareInfo& info) override;

  SCOUT_MINI_HARDWARE_PUBLIC
  std::vector<hardware_interface::StateInterface> export_state_interfaces() override;

  SCOUT_MINI_HARDWARE_PUBLIC
  std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;

  SCOUT_MINI_HARDWARE_PUBLIC
  hardware_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State& previous_state) override;

  SCOUT_MINI_HARDWARE_PUBLIC
  hardware_interface::CallbackReturn on_deactivate(const rclcpp_lifecycle::State& previous_state) override;

  SCOUT_MINI_HARDWARE_PUBLIC
  hardware_interface::return_type read(const rclcpp::Time& time, const rclcpp::Duration& period) override;

  SCOUT_MINI_HARDWARE_PUBLIC
  hardware_interface::return_type write(const rclcpp::Time& time, const rclcpp::Duration& period) override;

private:
  /// Receive loop run on a background thread.
  void receive();
  /// Route one CAN frame to its parser by identifier.
  void decode(uint32_t id, const uint8_t* data);
  void robotState(const uint8_t* data);
  void motorState(size_t index, const uint8_t* data);
  void driverState(size_t index, const uint8_t* data);
  void lightState(const uint8_t* data);
  void velocity(const uint8_t* data);
  void sendLightCommand(const scout_mini_msgs::msg::LightCommand::SharedPtr& msg);
  /// Send one 8-byte standard frame. Returns false and logs on failure.
  bool sendFrame(uint32_t id, const std::array<uint8_t, 8>& data);

  std::shared_ptr<rclcpp::Node> node_;

  std::vector<double> hw_commands_, hw_positions_, hw_velocities_, hw_efforts_;

  rclcpp::Publisher<scout_mini_msgs::msg::DriverState>::SharedPtr pub_driver_state_;
  rclcpp::Publisher<scout_mini_msgs::msg::LightState>::SharedPtr pub_light_state_;
  rclcpp::Publisher<scout_mini_msgs::msg::MotorState>::SharedPtr pub_motor_state_;
  rclcpp::Publisher<scout_mini_msgs::msg::RobotState>::SharedPtr pub_robot_state_;
  std::shared_ptr<realtime_tools::RealtimePublisher<scout_mini_msgs::msg::DriverState>> rp_driver_state_;
  std::shared_ptr<realtime_tools::RealtimePublisher<scout_mini_msgs::msg::LightState>> rp_light_state_;
  std::shared_ptr<realtime_tools::RealtimePublisher<scout_mini_msgs::msg::MotorState>> rp_motor_state_;
  std::shared_ptr<realtime_tools::RealtimePublisher<scout_mini_msgs::msg::RobotState>> rp_robot_state_;
  rclcpp::Subscription<scout_mini_msgs::msg::LightCommand>::SharedPtr sub_led_cmd_;

  std::unique_ptr<drivers::socketcan::SocketCanSender> sender_;
  std::unique_ptr<drivers::socketcan::SocketCanReceiver> receiver_;
  std::unique_ptr<std::thread> receiver_thread_;
  std::atomic<bool> running_{ false };

  std::string interface_;
  std::chrono::nanoseconds timeout_ns_{ 0 }, interval_ns_{ 0 };
  double wheel_radius_{ 0.0 }, wheel_separation_{ 0.0 };
};

}  // namespace scout_mini_hardware

#endif  // SCOUT_MINI_HARDWARE__SCOUT_MINI_HARDWARE_HPP_
