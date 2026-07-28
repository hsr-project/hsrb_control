/*
Copyright (c) 2026 TOYOTA MOTOR CORPORATION
All rights reserved.
Redistribution and use in source and binary forms, with or without
modification, are permitted (subject to the limitations in the disclaimer
below) provided that the following conditions are met:
* Redistributions of source code must retain the above copyright notice, this
  list of conditions and the following disclaimer.
* Redistributions in binary form must reproduce the above copyright notice,
  this list of conditions and the following disclaimer in the documentation
  and/or other materials provided with the distribution.
* Neither the name of the copyright holder nor the names of its contributors may be used
  to endorse or promote products derived from this software without specific
  prior written permission.
NO EXPRESS OR IMPLIED LICENSES TO ANY PARTY'S PATENT RIGHTS ARE GRANTED BY THIS
LICENSE. THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
"AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO,
THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE
GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION)
HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT
OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH
DAMAGE.
*/
#include "hsrb_hw.hpp"

#include <utility>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <tmc_exxx_servo_motor_protocol/control_table.hpp>
#include <tmc_utils/parameters.hpp>

namespace {
// TODO(Masuda) 現在のparamはhsre ver2 mock用なので，機体がきちんと出来たらそちらに合わせる
const char* const kDefaultRS485Device = "/dev/ttyUSB_SERVO";
const bool kDefaultUSB485 = true;
const int32_t kDefaultNetworkTimeout = 100000000;
const int32_t kDefaultNetworkTick = 10000;
}  // unnamed namespace

namespace hsrb_robot_hardware {

template<class Network, class Protocol, class JointComm, class GripperComm, class Joint, class Gripper>
CallbackReturn HsrbHwBase<Network, Protocol, JointComm, GripperComm, Joint, Gripper>::on_init(
    const hardware_interface::HardwareInfo& hardware_info) {
  auto nh = rclcpp::Node::make_shared("hsrb_hw");
  nh_ = nh;
  info_ = hardware_info;
  if (info_.joints.empty()) {
    RCLCPP_FATAL(nh->get_logger(), "No joint settings.");
    return CallbackReturn::ERROR;
  }

  runstop_sub_ = nh_->create_subscription<std_msgs::msg::Bool>(
      "/runstop_button",
      rclcpp::QoS(1).best_effort(),
      std::bind(
        &HsrbHwBase<Network, Protocol, JointComm, GripperComm, Joint, Gripper>::runstopCallback,
        this,
        std::placeholders::_1));

  // Load parameters
  std::vector<JointParameters> joint_param_seq;
  for (const auto& joint_info : info_.joints) {
    joint_param_seq.push_back(JointParameters(nh, joint_info));
  }

  // exxx amp communication
  const auto rs485_device = tmc_utils::GetParameter<std::string>(nh, "rs485_device", kDefaultRS485Device);
  const auto use_usb = tmc_utils::GetParameter<bool>(nh, "use_usb", kDefaultUSB485);
  const auto network_timeout = tmc_utils::GetParameter<int32_t>(nh, "network_timeout", kDefaultNetworkTimeout);
  const auto network_tick = tmc_utils::GetParameter<int32_t>(nh, "network_tick", kDefaultNetworkTick);

  boost::system::error_code error;
  network_ = std::make_shared<Network>(rs485_device, error, use_usb, network_timeout, network_tick);
  if (error) {
    RCLCPP_FATAL_STREAM(nh->get_logger(),
                        "System cannot communicate with servo motors. Error message: " << error.message());
    return CallbackReturn::ERROR;
  }
  protocol_ = std::make_shared<Protocol>(network_);

  // Retrieve control table
  std::shared_ptr<tmc_exxx_servo_motor_protocol::ControlTable> table(new tmc_exxx_servo_motor_protocol::ControlTable());
  auto package_path = ament_index_cpp::get_package_share_directory("exxx_control_table");
  std::string table_path;
  if (!LoadControlTable(protocol_, joint_param_seq.front().motor_id, package_path, table, table_path)) {
    RCLCPP_FATAL(nh->get_logger(), "System cannot load control table.");
    return CallbackReturn::ERROR;
  }

  // Set control table path
  nh->declare_parameter<std::string>("control_table_path", table_path);

  // Initialize joints
  for (auto i = 0; i < joint_param_seq.size(); ++i) {
    if (joint_param_seq[i].control_type == "Gripper") {
      auto comm = std::make_shared<GripperComm>(joint_param_seq[i].motor_id, protocol_, table);
      auto gripper_param = GripperJointParameters(info_.joints[i]);
      auto active_joint = std::make_shared<Gripper>(comm, joint_param_seq[i], gripper_param);
      active_joints_.emplace_back(active_joint);
    } else if (joint_param_seq[i].control_type == "Observer") {
      auto comm = std::make_shared<ObserverCommunication>(joint_param_seq[i].motor_id, protocol_, table);
      auto active_joint = std::make_shared<GripperObserverJoint>(comm, joint_param_seq[i]);
      active_joints_.emplace_back(active_joint);
    } else {
      auto comm = std::make_shared<JointComm>(joint_param_seq[i].motor_id, protocol_, table);
      auto active_joint = std::make_shared<Joint>(comm, joint_param_seq[i]);
      active_joints_.emplace_back(active_joint);
    }
  }
  init_act_server_ = nh->create_service<tmc_control_msgs::srv::InitActuatorEncorder>(
      "initialize_actuator_encorder",
      std::bind(&HsrbHwBase<Network, Protocol, JointComm, GripperComm, Joint, Gripper>::InitActuatorEncorderCallback,
                this, std::placeholders::_1, std::placeholders::_2));

  // Create thread for spin
  do_interrupt_ = false;
  spinner_ = std::thread(
    std::bind(&HsrbHwBase<Network, Protocol, JointComm, GripperComm, Joint, Gripper>::spin_some_thread,
              this, nh_->get_node_base_interface()));
  spinner_.detach();
  return CallbackReturn::SUCCESS;
}

template<class Network, class Protocol, class JointComm, class GripperComm, class Joint, class Gripper>
CallbackReturn HsrbHwBase<Network, Protocol, JointComm, GripperComm, Joint, Gripper>::on_configure(
    const rclcpp_lifecycle::State& previous_state) {
  return CallbackReturn::SUCCESS;
}

template<class Network, class Protocol, class JointComm, class GripperComm, class Joint, class Gripper>
std::vector<hardware_interface::StateInterface>
HsrbHwBase<Network, Protocol, JointComm, GripperComm, Joint, Gripper>::export_state_interfaces() {
  std::vector<hardware_interface::StateInterface> state_interfaces;
  for (auto joint : active_joints_) {
    auto state_interface = joint->export_state_interfaces();
    std::move(state_interface.begin(), state_interface.end(), std::back_inserter(state_interfaces));
  }
  return state_interfaces;
}

template<class Network, class Protocol, class JointComm, class GripperComm, class Joint, class Gripper>
std::vector<hardware_interface::CommandInterface>
HsrbHwBase<Network, Protocol, JointComm, GripperComm, Joint, Gripper>::export_command_interfaces() {
  std::vector<hardware_interface::CommandInterface> command_interfaces;
  for (auto joint : active_joints_) {
    auto command_interface = joint->export_command_interfaces();
    std::move(command_interface.begin(), command_interface.end(), std::back_inserter(command_interfaces));
  }
  return command_interfaces;
}

template<class Network, class Protocol, class JointComm, class GripperComm, class Joint, class Gripper>
CallbackReturn HsrbHwBase<Network, Protocol, JointComm, GripperComm, Joint, Gripper>::on_activate(
  const rclcpp_lifecycle::State& previous_state) {
  for (auto joint : active_joints_) {
    joint->start();
  }
  return CallbackReturn::SUCCESS;
}

template<class Network, class Protocol, class JointComm, class GripperComm, class Joint, class Gripper>
CallbackReturn HsrbHwBase<Network, Protocol, JointComm, GripperComm, Joint, Gripper>::on_deactivate(
  const rclcpp_lifecycle::State& previous_state) {
  for (auto joint : active_joints_) {
    joint->stop();
  }
  return CallbackReturn::SUCCESS;
}

template<class Network, class Protocol, class JointComm, class GripperComm, class Joint, class Gripper>
hardware_interface::return_type HsrbHwBase<Network, Protocol, JointComm, GripperComm, Joint, Gripper>::read(
    const rclcpp::Time& time, const rclcpp::Duration& period) {
  if (emergency_stop_.load()) {
    return hardware_interface::return_type::OK;
  }
  for (auto joint : active_joints_) {
    joint->read();
  }
  return hardware_interface::return_type::OK;
}

template<class Network, class Protocol, class JointComm, class GripperComm, class Joint, class Gripper>
hardware_interface::return_type HsrbHwBase<Network, Protocol, JointComm, GripperComm, Joint, Gripper>::write(
    const rclcpp::Time& time, const rclcpp::Duration& period) {
  if (emergency_stop_.load()) {
    return hardware_interface::return_type::OK;
  }
  for (auto joint : active_joints_) {
    joint->write();
    // If there is a request for encoder initialization, search for the requested axis
    // Call AvagoAvePos instruction
    if (is_reset_requested_) {
      if (std::find(reset_joints_names_.begin(), reset_joints_names_.end(), joint->joint_name()) !=
          reset_joints_names_.end()) {
        if (!joint->ResetEncoderPosition()) {
          success_init_act_ = false;
        }
      }
    }
  }
  is_reset_requested_ = false;
  return hardware_interface::return_type::OK;
}

/// Synchronize joint angle encoder and actuator encoder
/// Set that the service was called in cue
/// Return success_init_act_ with the result
/// @param req Request
/// @param res Response
template<class Network, class Protocol, class JointComm, class GripperComm, class Joint, class Gripper>
void HsrbHwBase<Network, Protocol, JointComm, GripperComm, Joint, Gripper>::InitActuatorEncorderCallback(
    const std::shared_ptr<tmc_control_msgs::srv::InitActuatorEncorder::Request> req,
    const std::shared_ptr<tmc_control_msgs::srv::InitActuatorEncorder::Response> res) {
  int kSyncTime = 500;

  success_init_act_ = true;
  reset_joints_names_ = req->joint_names;
  is_reset_requested_ = true;
  std::this_thread::sleep_for(std::chrono::milliseconds(kSyncTime));
  res->success = success_init_act_;

  return;
}

template<class Network, class Protocol, class JointComm, class GripperComm, class Joint, class Gripper>
void HsrbHwBase<Network, Protocol, JointComm, GripperComm, Joint, Gripper>::spin_some_thread(
  const rclcpp::node_interfaces::NodeBaseInterface::SharedPtr node) {
  while (rclcpp::ok()) {
    rclcpp::spin_some(node);
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
  }
}

template<class Network, class Protocol, class JointComm, class GripperComm, class Joint, class Gripper>
void HsrbHwBase<Network, Protocol, JointComm, GripperComm, Joint, Gripper>::runstopCallback(
    const std_msgs::msg::Bool::SharedPtr msg) {
  emergency_stop_.store(msg->data);
}

}  // namespace hsrb_robot_hardware


#include "pluginlib/class_list_macros.hpp"

PLUGINLIB_EXPORT_CLASS(
  hsrb_robot_hardware::HsrbHW,
  hardware_interface::SystemInterface)
