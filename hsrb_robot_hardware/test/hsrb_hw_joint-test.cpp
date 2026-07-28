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
/// @brief Test class for joint control

#include "../src/hsrb_robot_hardware/hsrb_hw_joint.hpp"

#include <cmath>

#include <tmc_exxx_servo_motor_protocol/exxx_error_category.hpp>

#include "../src/hsrb_robot_hardware/joint_communication.hpp"
#include "mocks.hpp"

namespace {

const boost::system::error_code kSuccess =
    boost::system::error_code(boost::system::errc::success, boost::system::system_category());
const boost::system::error_code kTimeOut =
    boost::system::error_code(boost::system::errc::timed_out, boost::system::system_category());

template<typename TYPE>
double ExtractValue(const std::vector<TYPE>& handles, const std::string& name) {
  for (const auto& handle : handles) {
    if (handle.get_interface_name() == name) {
      double temp_value = 0.0;
      static_cast<void>(handle.get_value(temp_value));
      return temp_value;
    }
  }
  return 0.0;
}

template<typename TYPE>
double ExtractValue(const std::vector<TYPE>& handles, const std::string& joint_name, const std::string& if_name) {
  for (const auto& handle : handles) {
    if (handle.get_prefix_name() == joint_name && handle.get_interface_name() == if_name) {
      double temp_value = 0.0;
      static_cast<void>(handle.get_value(temp_value));
      return temp_value;
    }
  }
  return 0.0;
}


void SetCommandValue(const std::string& name, double value,
                     std::vector<hardware_interface::CommandInterface>& handles) {
  for (auto& handle : handles) {
    if (handle.get_interface_name() == name) {
      static_cast<void>(handle.set_value(value));
      return;
    }
  }
}

}  // namespace

namespace hsrb_robot_hardware {

class ActiveJointTest : public ::testing::Test {
 protected:
  void SetUp() override;

  JointParameters params_;
  std::shared_ptr<JointCommunicationMock> comm_;

  std::shared_ptr<ActiveJoint> joint_;
};

void ActiveJointTest::SetUp() {
  params_ = JointParameters();
  params_.joint_name = "test_joint";
  params_.reduction = 2.0;
  params_.position_min = -10.0;
  params_.position_max = 10.0;
  params_.position_offset = 0.3;
  params_.default_drive_mode = 5.0;
  params_.velocity_limit = 0.2;
  params_.motor_to_joint_gear_ratio = 4.0;
  params_.torque_constant = 5.0;
  params_.motor_id = 6;

  comm_ = std::make_shared<JointCommunicationMock>();
  joint_ = std::make_shared<ActiveJoint>(comm_, params_);
}

// Normal case for start
TEST_F(ActiveJointTest, StartNormal) {
  EXPECT_CALL(*comm_, ResetAlarm()).Times(1);
  EXPECT_CALL(*comm_, ResetDriveMode(5)).Times(1);
  EXPECT_CALL(*comm_, GetCurrentPosition(kMotorAxis, ::testing::_))
      .Times(1).WillRepeatedly(::testing::SetArgReferee<1>(3.0));
  EXPECT_CALL(*comm_, ResetVelocityLimit(0.2)).Times(1);

  joint_->start();
  EXPECT_EQ(ExtractValue(joint_->export_command_interfaces(), hardware_interface::HW_IF_POSITION), 3.0 / 2.0 + 0.3);
}

// Normal case for start, wheel
TEST_F(ActiveJointTest, StartWheel) {
  params_.control_type = "Wheel";
  joint_ = std::make_shared<ActiveJoint>(comm_, params_);

  EXPECT_CALL(*comm_, ResetAlarm()).Times(1);
  EXPECT_CALL(*comm_, ResetDriveMode(5)).Times(1);
  EXPECT_CALL(*comm_, ResetVelocityLimit(0.2)).Times(1);
  EXPECT_CALL(*comm_, GetCurrentPosition(kMotorAxis, ::testing::_)).Times(1);
  EXPECT_CALL(*comm_, ResetPosition()).Times(1);

  joint_->start();
}

// Check start for each drive_mode
TEST_F(ActiveJointTest, StartWithDriveMode) {
  // Usage range 3: speed_4: position_5: speed + position (MR)_6: speed (AVAGO)_7: speed + position (AVAGO)_8: position (AVAGO)
  std::vector<std::tuple<uint8_t, JointAxis, uint32_t>> test_cases = {
      {3, kMotorAxis, 0}, {4, kMotorAxis, 1}, {5, kMotorAxis, 1},
      {6, kMotorAxis, 0}, {7, kOutputAxis, 1}, {8, kOutputAxis, 1}};

  EXPECT_CALL(*comm_, ResetAlarm()).Times(test_cases.size());
  EXPECT_CALL(*comm_, ResetVelocityLimit(0.2)).Times(test_cases.size());

  for (const auto& test_case : test_cases) {
    params_.default_drive_mode = std::get<0>(test_case);
    joint_ = std::make_shared<ActiveJoint>(comm_, params_);

    EXPECT_CALL(*comm_, ResetDriveMode(std::get<0>(test_case))).Times(1);
    EXPECT_CALL(*comm_, GetCurrentPosition(std::get<1>(test_case), ::testing::_)).Times(std::get<2>(test_case));
    joint_->start();
  }
}

// Normal case for read
TEST_F(ActiveJointTest, ReadNormal) {
  JointCommunication::ReadValues values;
  values.motor_outaxis_position = 1.0;
  values.motor_outaxis_velocity = 2.0;
  values.joint_calc_outaxis_correct_position = 3.0;
  values.current = 4.0;
  values.temperature = 5.0;

  const double position_motor = 1.0 / 2.0 + 0.3;
  const double position_outaxis = 3.0 / 2.0 + 0.3;
  std::vector<std::tuple<uint8_t, double>> test_cases = {{3, position_motor},   {4, position_motor},
                                                         {5, position_motor},   {6, position_motor},
                                                         {7, position_outaxis}, {8, position_outaxis}};

  for (const auto& test_case : test_cases) {
    values.drive_mode = std::get<0>(test_case);

    EXPECT_CALL(*comm_, Read(::testing::_))
        .Times(1)
        .WillRepeatedly(::testing::DoAll(::testing::SetArgReferee<0>(values), ::testing::Return(kSuccess)));

    joint_->read();
    EXPECT_EQ(ExtractValue(joint_->export_state_interfaces(), hardware_interface::HW_IF_POSITION),
              std::get<1>(test_case));
    EXPECT_EQ(ExtractValue(joint_->export_state_interfaces(), hardware_interface::HW_IF_VELOCITY), 1.0);
    EXPECT_EQ(ExtractValue(joint_->export_state_interfaces(), hardware_interface::HW_IF_EFFORT), 10.0);
    EXPECT_EQ(ExtractValue(joint_->export_state_interfaces(), "current_drive_mode"), values.drive_mode);
    EXPECT_EQ(ExtractValue(joint_->export_state_interfaces(), "motor_id"), 6.0);
    EXPECT_EQ(ExtractValue(joint_->export_state_interfaces(), "temperature"), values.temperature);
    EXPECT_EQ(ExtractValue(joint_->export_state_interfaces(), "current"), values.current);
    EXPECT_EQ(ExtractValue(joint_->export_state_interfaces(), "warning_status"), 0.0);
    EXPECT_EQ(ExtractValue(joint_->export_state_interfaces(), "error_status"), 0.0);
    EXPECT_EQ(ExtractValue(joint_->export_state_interfaces(), "safety_alarm_status"), 0.0);
    EXPECT_EQ(ExtractValue(joint_->export_state_interfaces(), "connection_error_rate"), 0.0);
  }
}

// Values are not updated when read fails
TEST_F(ActiveJointTest, ReadError) {
  JointCommunication::ReadValues values;
  values.motor_outaxis_position = 1.0;
  values.motor_outaxis_velocity = 2.0;
  values.joint_calc_outaxis_correct_position = 3.0;
  values.current = 4.0;
  values.drive_mode = 5;
  values.temperature = 6.0;

  EXPECT_CALL(*comm_, Read(::testing::_))
      .Times(1)
      .WillRepeatedly(::testing::DoAll(::testing::SetArgReferee<0>(values), ::testing::Return(kTimeOut)));

  joint_->read();
  EXPECT_EQ(ExtractValue(joint_->export_state_interfaces(), hardware_interface::HW_IF_POSITION), 0.0);
  EXPECT_EQ(ExtractValue(joint_->export_state_interfaces(), hardware_interface::HW_IF_VELOCITY), 0.0);
  EXPECT_EQ(ExtractValue(joint_->export_state_interfaces(), hardware_interface::HW_IF_EFFORT), 0.0);
  EXPECT_EQ(ExtractValue(joint_->export_state_interfaces(), "current_drive_mode"), 0.0);
  EXPECT_EQ(ExtractValue(joint_->export_state_interfaces(), "motor_id"), 6.0);
  EXPECT_EQ(ExtractValue(joint_->export_state_interfaces(), "temperature"), 0.0);
  EXPECT_EQ(ExtractValue(joint_->export_state_interfaces(), "current"), 0.0);
  EXPECT_EQ(ExtractValue(joint_->export_state_interfaces(), "connection_error_rate"), 0.001);
}

// Warn occurrence
TEST_F(ActiveJointTest, WarningOccured) {
  auto error_code = boost::system::error_code(0x1100, tmc_exxx_servo_motor_protocol::ExxxWarningCategory());

  EXPECT_CALL(*comm_, Read(::testing::_)).Times(1).WillRepeatedly(::testing::Return(error_code));
  EXPECT_CALL(*comm_, ReadAlarm(::testing::_)).Times(0);
  EXPECT_CALL(*comm_, ReadSafetyAlarm(::testing::_)).Times(0);

  joint_->read();
  EXPECT_EQ(ExtractValue(joint_->export_state_interfaces(), "warning_status"), 0x1100);
  EXPECT_EQ(ExtractValue(joint_->export_state_interfaces(), "error_status"), 0.0);
  EXPECT_EQ(ExtractValue(joint_->export_state_interfaces(), "safety_alarm_status"), 0.0);
  EXPECT_EQ(ExtractValue(joint_->export_state_interfaces(), "connection_error_rate"), 0.0);

  error_code = boost::system::error_code(0x0110, tmc_exxx_servo_motor_protocol::ExxxWarningCategory());
  EXPECT_CALL(*comm_, Read(::testing::_)).Times(2).WillRepeatedly(::testing::Return(error_code));

  joint_->read();
  EXPECT_EQ(ExtractValue(joint_->export_state_interfaces(), "warning_status"), 0x1110);
  EXPECT_EQ(ExtractValue(joint_->export_state_interfaces(), "connection_error_rate"), 0.0);

  // Specification: reset with write, assign values to interface with read
  joint_->write();
  joint_->read();
  EXPECT_EQ(ExtractValue(joint_->export_state_interfaces(), "warning_status"), 0x0110);
  EXPECT_EQ(ExtractValue(joint_->export_state_interfaces(), "connection_error_rate"), 0.0);
}

// Alarm occurrence
TEST_F(ActiveJointTest, AlarmOccured) {
  boost::system::error_code error_code(tmc_exxx_servo_motor_protocol::exxx_warning_code::kExxxWarningCodeAlarmStatus,
                                       tmc_exxx_servo_motor_protocol::ExxxWarningCategory());
  EXPECT_CALL(*comm_, Read(::testing::_)).Times(3).WillRepeatedly(::testing::Return(error_code));

  EXPECT_CALL(*comm_, ReadAlarm(::testing::_))
      .Times(1)
      .WillRepeatedly(::testing::DoAll(::testing::SetArgReferee<0>(static_cast<double>(0x0011)),
                                       ::testing::Return(error_code)));
  EXPECT_CALL(*comm_, ReadSafetyAlarm(::testing::_))
      .Times(1)
      .WillRepeatedly(::testing::DoAll(::testing::SetArgReferee<0>(static_cast<double>(0x00001100)),
                                       ::testing::Return(error_code)));

  joint_->read();
  // Specification: filter out warn indicating an alarm exists
  EXPECT_EQ(ExtractValue(joint_->export_state_interfaces(), "warning_status"), 0.0);
  EXPECT_EQ(ExtractValue(joint_->export_state_interfaces(), "error_status"), 0x0011);
  EXPECT_EQ(ExtractValue(joint_->export_state_interfaces(), "safety_alarm_status"), 0x00001100);

  EXPECT_CALL(*comm_, ReadAlarm(::testing::_))
      .Times(2)
      .WillRepeatedly(::testing::DoAll(::testing::SetArgReferee<0>(static_cast<double>(0x0110)),
                                       ::testing::Return(error_code)));
  EXPECT_CALL(*comm_, ReadSafetyAlarm(::testing::_))
      .Times(2)
      .WillRepeatedly(::testing::DoAll(::testing::SetArgReferee<0>(static_cast<double>(0x00011000)),
                                       ::testing::Return(error_code)));

  joint_->read();
  EXPECT_EQ(ExtractValue(joint_->export_state_interfaces(), "error_status"), 0x0111);
  EXPECT_EQ(ExtractValue(joint_->export_state_interfaces(), "safety_alarm_status"), 0x00011100);

  joint_->write();
  joint_->read();
  EXPECT_EQ(ExtractValue(joint_->export_state_interfaces(), "error_status"), 0x0110);
  EXPECT_EQ(ExtractValue(joint_->export_state_interfaces(), "safety_alarm_status"), 0x00011000);
}

// Write position command with write
TEST_F(ActiveJointTest, WritePosition) {
  auto command_handles = joint_->export_command_interfaces();
  SetCommandValue(hardware_interface::HW_IF_POSITION, 1.0, command_handles);

  std::vector<uint8_t> drive_modes = {4, 5, 7, 8, 9};
  for (auto drive_mode : drive_modes) {
    JointCommunication::ReadValues values;
    values.drive_mode = drive_mode;

    EXPECT_CALL(*comm_, Read(::testing::_))
        .Times(1)
        .WillRepeatedly(::testing::DoAll(::testing::SetArgReferee<0>(values), ::testing::Return(kSuccess)));
    joint_->read();

    EXPECT_CALL(*comm_, WriteCommandPosition((1.0 - 0.3) * 2.0)).Times(1).WillRepeatedly(::testing::Return(kSuccess));
    EXPECT_CALL(*comm_, WriteCommandVelocity(::testing::_)).Times(0);
    joint_->write();
  }
}

// Write position command with write, rounded by min/max
TEST_F(ActiveJointTest, WritePositionOverLimit) {
  JointCommunication::ReadValues values;
  values.drive_mode = 4;

  EXPECT_CALL(*comm_, Read(::testing::_))
      .Times(1)
      .WillRepeatedly(::testing::DoAll(::testing::SetArgReferee<0>(values), ::testing::Return(kSuccess)));
  joint_->read();

  auto command_handles = joint_->export_command_interfaces();

  SetCommandValue(hardware_interface::HW_IF_POSITION, 100.0, command_handles);
  EXPECT_CALL(*comm_, WriteCommandPosition((10.0 - 0.3) * 2.0)).Times(1).WillRepeatedly(::testing::Return(kSuccess));
  EXPECT_CALL(*comm_, WriteCommandVelocity(::testing::_)).Times(0);
  joint_->write();

  SetCommandValue(hardware_interface::HW_IF_POSITION, -100.0, command_handles);
  EXPECT_CALL(*comm_, WriteCommandPosition((-10.0 - 0.3) * 2.0)).Times(1).WillRepeatedly(::testing::Return(kSuccess));
  EXPECT_CALL(*comm_, WriteCommandVelocity(::testing::_)).Times(0);
  joint_->write();
}

// Write speed command with write
TEST_F(ActiveJointTest, WriteVelocity) {
  std::vector<uint8_t> drive_modes = { 3, 6 };
  for (auto drive_mode : drive_modes) {
    JointCommunication::ReadValues values;
    values.drive_mode = drive_mode;

    EXPECT_CALL(*comm_, Read(::testing::_))
        .Times(1)
        .WillRepeatedly(::testing::DoAll(::testing::SetArgReferee<0>(values), ::testing::Return(kSuccess)));
    joint_->read();

    auto command_handles = joint_->export_command_interfaces();
    SetCommandValue(hardware_interface::HW_IF_VELOCITY, 1.0, command_handles);

    EXPECT_CALL(*comm_, WriteCommandPosition(::testing::_)).Times(0);
    EXPECT_CALL(*comm_, WriteCommandVelocity(1.0 * 2.0)).Times(1).WillRepeatedly(::testing::Return(kSuccess));
    joint_->write();
  }
}

// Write current command with write
TEST_F(ActiveJointTest, WriteCurrent) {
  std::vector<uint8_t> drive_modes = { 2 };
  for (auto drive_mode : drive_modes) {
    JointCommunication::ReadValues values;
    values.drive_mode = drive_mode;

    EXPECT_CALL(*comm_, Read(::testing::_))
        .Times(1)
        .WillRepeatedly(::testing::DoAll(::testing::SetArgReferee<0>(values), ::testing::Return(kSuccess)));
    joint_->read();

    auto command_handles = joint_->export_command_interfaces();
    SetCommandValue("command_current", 1.0, command_handles);

    EXPECT_CALL(*comm_, WriteCommandCurrent(1.0)).Times(1).WillRepeatedly(::testing::Return(kSuccess));
    joint_->write();
  }
}

// Write control mode with write
TEST_F(ActiveJointTest, WriteDriveMode) {
  auto command_handles = joint_->export_command_interfaces();
  SetCommandValue("command_drive_mode", 5.0, command_handles);

  EXPECT_CALL(*comm_, SetDriveMode(5)).Times(1).WillRepeatedly(::testing::Return(kSuccess));
  joint_->write();

  EXPECT_EQ(ExtractValue(command_handles, "command_drive_mode"), -1.0);
}

// Write zero-point reset command with write
TEST_F(ActiveJointTest, WriteResetZeroPosition) {
  auto command_handles = joint_->export_command_interfaces();
  SetCommandValue("reset_zero_position", -0.1, command_handles);

  EXPECT_CALL(*comm_, ResetZeroPosition(-0.1)).Times(1).WillRepeatedly(::testing::Return(kSuccess));

  joint_->write();
  EXPECT_TRUE(std::isnan(ExtractValue(command_handles, "reset_zero_position")));
}

// Write position/speed command failure with write
TEST_F(ActiveJointTest, WriteCommandError) {
  EXPECT_CALL(*comm_, WriteCommandPosition(::testing::_)).WillRepeatedly(::testing::Return(kTimeOut));
  EXPECT_CALL(*comm_, WriteCommandVelocity(::testing::_)).WillRepeatedly(::testing::Return(kTimeOut));

  std::vector<uint8_t> drive_modes = {3, 4, 5, 6, 7, 8, 9};
  double previous_error_rate = 0.0;
  for (auto drive_mode : drive_modes) {
    JointCommunication::ReadValues values;
    values.drive_mode = drive_mode;

    EXPECT_CALL(*comm_, Read(::testing::_))
        .Times(1)
        .WillRepeatedly(::testing::DoAll(::testing::SetArgReferee<0>(values), ::testing::Return(kSuccess)));
    joint_->read();
    joint_->write();

    const auto current_error_rate = ExtractValue(joint_->export_state_interfaces(), "connection_error_rate");
    EXPECT_GT(current_error_rate, previous_error_rate);
    previous_error_rate = current_error_rate;
  }
}

// Write control mode failure with write
TEST_F(ActiveJointTest, WriteDriveModeError) {
  auto command_handles = joint_->export_command_interfaces();
  SetCommandValue("command_drive_mode", 5.0, command_handles);

  EXPECT_CALL(*comm_, SetDriveMode(::testing::_)).WillRepeatedly(::testing::Return(kTimeOut));
  joint_->write();

  EXPECT_GT(ExtractValue(joint_->export_state_interfaces(), "connection_error_rate"), 0.0);
}

// Reset speed command with read
TEST_F(ActiveJointTest, ResetCommandVelocity) {
  auto command_handles = joint_->export_command_interfaces();
  SetCommandValue(hardware_interface::HW_IF_VELOCITY, 1.0, command_handles);

  JointCommunication::ReadValues values;
  values.drive_mode = 3;

  EXPECT_CALL(*comm_, Read(::testing::_))
      .Times(1)
      .WillRepeatedly(::testing::DoAll(::testing::SetArgReferee<0>(values), ::testing::Return(kSuccess)));
  joint_->read();

  EXPECT_CALL(*comm_, WriteCommandVelocity(0.0)).Times(1).WillRepeatedly(::testing::Return(kSuccess));
  joint_->write();
}

// Check parameter writing
TEST_F(ActiveJointTest, WriteParameter) {
  auto command_handles = joint_->export_command_interfaces();
  SetCommandValue("writer/command_index", 119.0, command_handles);
  SetCommandValue("writer/value", 42.0, command_handles);
  SetCommandValue("writer/has_command", 1.0, command_handles);
  SetCommandValue("writer/trial_num", 0.0, command_handles);

  EXPECT_CALL(*comm_, GetCommandName(::testing::_)).WillRepeatedly(::testing::Return("const_velocity_igain"));
  EXPECT_CALL(*comm_, WriteControlTableItem(::testing::_, ::testing::_, ::testing::_))
      .WillRepeatedly(::testing::Return(kSuccess));

  joint_->write();
}
// Check parameter reading
TEST_F(ActiveJointTest, ReadParameter) {
  auto command_handles = joint_->export_command_interfaces();
  SetCommandValue("reader/command_index", 119.0, command_handles);
  SetCommandValue("reader/value", 42.0, command_handles);
  SetCommandValue("reader/has_command", 1.0, command_handles);
  SetCommandValue("reader/trial_num", 0.0, command_handles);

  EXPECT_CALL(*comm_, GetCommandName(::testing::_)).WillRepeatedly(::testing::Return("const_velocity_igain"));
  EXPECT_CALL(*comm_, ReadControlTableItem(::testing::_, ::testing::_)).WillRepeatedly(::testing::Return(kSuccess));

  joint_->read();
}

// Normal case for stop, reset command value to current value with stop
TEST_F(ActiveJointTest, StopNormal) {
  joint_->start();

  auto command_handles = joint_->export_command_interfaces();
  SetCommandValue(hardware_interface::HW_IF_POSITION, 1.0, command_handles);

  std::vector<uint8_t> drive_modes = {4, 5, 7, 8, 9};
  for (auto drive_mode : drive_modes) {
    JointCommunication::ReadValues values;
    values.drive_mode = drive_mode;

    EXPECT_CALL(*comm_, Read(::testing::_))
        .Times(1)
        .WillRepeatedly(::testing::DoAll(::testing::SetArgReferee<0>(values), ::testing::Return(kSuccess)));
    joint_->read();

    EXPECT_CALL(*comm_, WriteCommandPosition((1.0 - 0.3) * 2.0)).Times(1).WillRepeatedly(::testing::Return(kSuccess));
    EXPECT_CALL(*comm_, WriteCommandVelocity(::testing::_)).Times(0);
    joint_->write();
  }

  EXPECT_CALL(*comm_, GetCurrentPosition(kMotorAxis, ::testing::_))
      .Times(1).WillRepeatedly(::testing::SetArgReferee<1>(3.0));

  joint_->stop();
  EXPECT_EQ(ExtractValue(joint_->export_command_interfaces(), hardware_interface::HW_IF_POSITION), 3.0 / 2.0 + 0.3);
}

class GripperActiveJointTest : public ::testing::Test {
 protected:
  void SetUp() override;

  void SetDriveMode(uint32_t value, bool grasping_flag = false);

  JointParameters params_;
  GripperJointParameters gripper_params_;
  std::shared_ptr<GripperCommunicationMock> comm_;

  std::shared_ptr<GripperActiveJoint> joint_;
};

void GripperActiveJointTest::SetUp() {
  params_ = JointParameters();
  params_.joint_name = "test_joint";
  params_.reduction = 2.0;
  params_.position_offset = 0.3;
  params_.default_drive_mode = 21.0;
  params_.velocity_limit = 0.2;
  params_.motor_to_joint_gear_ratio = 4.0;
  params_.torque_constant = 5.0;

  gripper_params_.left_spring_joint = "left_joint";
  gripper_params_.right_spring_joint = "right_joint";

  comm_ = std::make_shared<GripperCommunicationMock>();
  joint_ = std::make_shared<GripperActiveJoint>(comm_, params_, gripper_params_);
}

void GripperActiveJointTest::SetDriveMode(uint32_t value, bool grasping_flag) {
  GripperCommunication::GripperValues values;
  values.drive_mode = value;
  values.hand_grasping_flag = grasping_flag ? 1.0 : -1.0;

  EXPECT_CALL(*comm_, Read(::testing::_))
      .Times(1)
      .WillRepeatedly(::testing::DoAll(::testing::SetArgReferee<0>(values), ::testing::Return(kSuccess)));
  joint_->read();
}

// Normal case for read
TEST_F(GripperActiveJointTest, ReadNormal) {
  GripperCommunication::GripperValues values;
  values.current = 10.0;
  values.temperature = 5.0;
  values.drive_mode = 31.0;
  values.hand_motor_position = 2.0;
  values.hand_left_position = 3.0;
  values.hand_right_position = 4.0;
  values.hand_motor_velocity = 5.0;
  values.hand_left_velocity = 6.0;
  values.hand_right_velocity = 7.0;
  values.hand_left_force = 8.0;
  values.hand_right_force = 9.0;
  values.hand_grasping_flag = 1.0 + 1e-7;

  EXPECT_CALL(*comm_, Read(::testing::_))
      .Times(1)
      .WillRepeatedly(::testing::DoAll(::testing::SetArgReferee<0>(values), ::testing::Return(kSuccess)));

  joint_->read();
  EXPECT_EQ(ExtractValue(joint_->export_state_interfaces(), "test_joint", hardware_interface::HW_IF_POSITION),
            2.0 / 2.0 + 0.3);
  EXPECT_EQ(ExtractValue(joint_->export_state_interfaces(), "test_joint", hardware_interface::HW_IF_VELOCITY),
            5.0 / 2.0);
  EXPECT_EQ(ExtractValue(joint_->export_state_interfaces(), "test_joint", hardware_interface::HW_IF_EFFORT),
            5.0 * 4.0 + 5.0);
  EXPECT_EQ(ExtractValue(joint_->export_state_interfaces(), "test_joint", "current_drive_mode"), 31.0);
  EXPECT_EQ(ExtractValue(joint_->export_state_interfaces(), "test_joint", "current_grasping_flag"), 1.0);

  EXPECT_EQ(ExtractValue(joint_->export_state_interfaces(), "test_joint", "temperature"), values.temperature);
  EXPECT_EQ(ExtractValue(joint_->export_state_interfaces(), "test_joint", "current"), values.current);

  EXPECT_EQ(ExtractValue(joint_->export_state_interfaces(), "left_joint", hardware_interface::HW_IF_POSITION),
            3.0 - 2.0);
  EXPECT_EQ(ExtractValue(joint_->export_state_interfaces(), "left_joint", hardware_interface::HW_IF_VELOCITY), 6.0);
  EXPECT_EQ(ExtractValue(joint_->export_state_interfaces(), "left_joint", hardware_interface::HW_IF_EFFORT), 8.0);

  EXPECT_EQ(ExtractValue(joint_->export_state_interfaces(), "right_joint", hardware_interface::HW_IF_POSITION),
            4.0 - 2.0);
  EXPECT_EQ(ExtractValue(joint_->export_state_interfaces(), "right_joint", hardware_interface::HW_IF_VELOCITY), 7.0);
  EXPECT_EQ(ExtractValue(joint_->export_state_interfaces(), "right_joint", hardware_interface::HW_IF_EFFORT), 9.0);
}

// Values are not updated when read fails
TEST_F(GripperActiveJointTest, ReadError) {
  GripperCommunication::GripperValues values;
  values.current = 10.0;
  values.drive_mode = 31.0;
  values.hand_motor_position = 2.0;
  values.hand_left_position = 3.0;
  values.hand_right_position = 4.0;
  values.hand_motor_velocity = 5.0;
  values.hand_left_velocity = 6.0;
  values.hand_right_velocity = 7.0;
  values.hand_left_force = 8.0;
  values.hand_right_force = 9.0;
  values.hand_grasping_flag = 1.0 + 1e-7;

  EXPECT_CALL(*comm_, Read(::testing::_))
      .Times(1)
      .WillRepeatedly(::testing::DoAll(::testing::SetArgReferee<0>(values), ::testing::Return(kTimeOut)));

  joint_->read();
  EXPECT_EQ(ExtractValue(joint_->export_state_interfaces(), "test_joint", hardware_interface::HW_IF_POSITION), 0.0);
  EXPECT_EQ(ExtractValue(joint_->export_state_interfaces(), "test_joint", hardware_interface::HW_IF_VELOCITY), 0.0);
  EXPECT_EQ(ExtractValue(joint_->export_state_interfaces(), "test_joint", hardware_interface::HW_IF_EFFORT), 0.0);
  EXPECT_EQ(ExtractValue(joint_->export_state_interfaces(), "test_joint", "current_drive_mode"), 0.0);
  EXPECT_EQ(ExtractValue(joint_->export_state_interfaces(), "test_joint", "current_grasping_flag"), -1.0);

  EXPECT_EQ(ExtractValue(joint_->export_state_interfaces(), "left_joint", hardware_interface::HW_IF_POSITION), 0.0);
  EXPECT_EQ(ExtractValue(joint_->export_state_interfaces(), "left_joint", hardware_interface::HW_IF_VELOCITY), 0.0);
  EXPECT_EQ(ExtractValue(joint_->export_state_interfaces(), "left_joint", hardware_interface::HW_IF_EFFORT), 0.0);

  EXPECT_EQ(ExtractValue(joint_->export_state_interfaces(), "right_joint", hardware_interface::HW_IF_POSITION), 0.0);
  EXPECT_EQ(ExtractValue(joint_->export_state_interfaces(), "right_joint", hardware_interface::HW_IF_VELOCITY), 0.0);
  EXPECT_EQ(ExtractValue(joint_->export_state_interfaces(), "right_joint", hardware_interface::HW_IF_EFFORT), 0.0);
}

// Alarm occurrence
TEST_F(GripperActiveJointTest, AlarmOccured) {
  boost::system::error_code error_code(tmc_exxx_servo_motor_protocol::exxx_warning_code::kExxxWarningCodeAlarmStatus,
                                       tmc_exxx_servo_motor_protocol::ExxxWarningCategory());
  EXPECT_CALL(*comm_, Read(::testing::_)).Times(3).WillRepeatedly(::testing::Return(error_code));

  EXPECT_CALL(*comm_, ReadAlarm(::testing::_))
      .Times(1)
      .WillRepeatedly(::testing::DoAll(::testing::SetArgReferee<0>(static_cast<double>(0x0011)),
                                       ::testing::Return(error_code)));
  EXPECT_CALL(*comm_, ReadSafetyAlarm(::testing::_))
      .Times(1)
      .WillRepeatedly(::testing::DoAll(::testing::SetArgReferee<0>(static_cast<double>(0x00001100)),
                                       ::testing::Return(error_code)));

  joint_->read();
  // Specification: filter out warn indicating an alarm exists
  EXPECT_EQ(ExtractValue(joint_->export_state_interfaces(), "warning_status"), 0.0);
  EXPECT_EQ(ExtractValue(joint_->export_state_interfaces(), "error_status"), 0x0011);
  EXPECT_EQ(ExtractValue(joint_->export_state_interfaces(), "safety_alarm_status"), 0x00001100);

  EXPECT_CALL(*comm_, ReadAlarm(::testing::_))
      .Times(2)
      .WillRepeatedly(::testing::DoAll(::testing::SetArgReferee<0>(static_cast<double>(0x0110)),
                                       ::testing::Return(error_code)));
  EXPECT_CALL(*comm_, ReadSafetyAlarm(::testing::_))
      .Times(2)
      .WillRepeatedly(::testing::DoAll(::testing::SetArgReferee<0>(static_cast<double>(0x00011000)),
                                       ::testing::Return(error_code)));

  joint_->read();
  EXPECT_EQ(ExtractValue(joint_->export_state_interfaces(), "error_status"), 0x0111);
  EXPECT_EQ(ExtractValue(joint_->export_state_interfaces(), "safety_alarm_status"), 0x00011100);

  joint_->write();
  joint_->read();
  EXPECT_EQ(ExtractValue(joint_->export_state_interfaces(), "error_status"), 0x0110);
  EXPECT_EQ(ExtractValue(joint_->export_state_interfaces(), "safety_alarm_status"), 0x00011000);
}

// Write position command with write
TEST_F(GripperActiveJointTest, WritePosition) {
  SetDriveMode(21);

  auto command_handles = joint_->export_command_interfaces();
  SetCommandValue(hardware_interface::HW_IF_POSITION, 1.0, command_handles);

  EXPECT_CALL(*comm_, WriteCommandPosition((1.0 - 0.3) * 2.0)).Times(1).WillRepeatedly(::testing::Return(kSuccess));
  EXPECT_CALL(*comm_, WriteCommandForce(::testing::_)).Times(0);
  EXPECT_CALL(*comm_, WriteCommandEffort(::testing::_)).Times(0);
  EXPECT_CALL(*comm_, WriteGraspingFlag(::testing::_)).Times(0);
  joint_->write();
}

// Write force command with write
TEST_F(GripperActiveJointTest, WriteForce) {
  SetDriveMode(22);

  auto command_handles = joint_->export_command_interfaces();
  SetCommandValue("command_force", 1.0, command_handles);

  EXPECT_CALL(*comm_, WriteCommandPosition(::testing::_)).Times(0);
  EXPECT_CALL(*comm_, WriteCommandForce(1.0)).Times(1).WillRepeatedly(::testing::Return(kSuccess));
  EXPECT_CALL(*comm_, WriteCommandEffort(::testing::_)).Times(0);
  EXPECT_CALL(*comm_, WriteGraspingFlag(::testing::_)).Times(0);
  joint_->write();
}

// Write grip command with write
TEST_F(GripperActiveJointTest, WriteGrasp) {
  auto command_handles = joint_->export_command_interfaces();
  SetCommandValue("effort", 2.0, command_handles);

  SetCommandValue("command_grasping_flag", 1.0, command_handles);
  SetDriveMode(20, false);

  EXPECT_CALL(*comm_, WriteCommandPosition(::testing::_)).Times(0);
  EXPECT_CALL(*comm_, WriteCommandForce(::testing::_)).Times(0);
  EXPECT_CALL(*comm_, WriteCommandEffort(2.0)).Times(1).WillRepeatedly(::testing::Return(kSuccess));
  EXPECT_CALL(*comm_, WriteGraspingFlag(true)).Times(1).WillRepeatedly(::testing::Return(kSuccess));
  joint_->write();

  SetCommandValue("command_grasping_flag", -1.0, command_handles);
  SetDriveMode(20, false);

  EXPECT_CALL(*comm_, WriteCommandPosition(::testing::_)).Times(0);
  EXPECT_CALL(*comm_, WriteCommandForce(::testing::_)).Times(0);
  EXPECT_CALL(*comm_, WriteCommandEffort(2.0)).Times(1).WillRepeatedly(::testing::Return(kSuccess));
  EXPECT_CALL(*comm_, WriteGraspingFlag(::testing::_)).Times(0);
  joint_->write();

  SetCommandValue("command_grasping_flag", 1.0, command_handles);
  SetDriveMode(20, true);

  EXPECT_CALL(*comm_, WriteCommandPosition(::testing::_)).Times(0);
  EXPECT_CALL(*comm_, WriteCommandForce(::testing::_)).Times(0);
  EXPECT_CALL(*comm_, WriteCommandEffort(2.0)).Times(1).WillRepeatedly(::testing::Return(kSuccess));
  EXPECT_CALL(*comm_, WriteGraspingFlag(::testing::_)).Times(0);
  joint_->write();

  SetCommandValue("command_grasping_flag", 1.0, command_handles);
  SetDriveMode(20, false);

  EXPECT_CALL(*comm_, WriteCommandPosition(::testing::_)).Times(0);
  EXPECT_CALL(*comm_, WriteCommandForce(::testing::_)).Times(0);
  EXPECT_CALL(*comm_, WriteCommandEffort(::testing::_)).Times(0);
  EXPECT_CALL(*comm_, WriteGraspingFlag(true)).Times(1).WillRepeatedly(::testing::Return(kTimeOut));
  joint_->write();
}

// Write control mode with write
TEST_F(GripperActiveJointTest, WriteDriveMode) {
  auto command_handles = joint_->export_command_interfaces();
  SetCommandValue("command_drive_mode", 23.0, command_handles);

  EXPECT_CALL(*comm_, SetDriveMode(23)).Times(1).WillRepeatedly(::testing::Return(kSuccess));
  joint_->write();

  EXPECT_EQ(ExtractValue(command_handles, "command_drive_mode"), -1.0);
}

// Write command failure with write
TEST_F(GripperActiveJointTest, WriteCommandError) {
  EXPECT_CALL(*comm_, WriteCommandPosition(::testing::_)).WillRepeatedly(::testing::Return(kTimeOut));
  EXPECT_CALL(*comm_, WriteCommandForce(::testing::_)).WillRepeatedly(::testing::Return(kTimeOut));
  EXPECT_CALL(*comm_, WriteCommandEffort(::testing::_)).WillRepeatedly(::testing::Return(kTimeOut));

  std::vector<uint8_t> drive_modes = {20, 21, 22};
  double previous_error_rate = 0.0;
  for (auto drive_mode : drive_modes) {
    SetDriveMode(drive_mode);

    joint_->write();

    const auto current_error_rate = ExtractValue(joint_->export_state_interfaces(), "connection_error_rate");
    EXPECT_GT(current_error_rate, previous_error_rate);
    previous_error_rate = current_error_rate;
  }
}

// Write control mode failure with write
TEST_F(GripperActiveJointTest, WriteDriveModeError) {
  auto command_handles = joint_->export_command_interfaces();
  SetCommandValue("command_drive_mode", 23.0, command_handles);

  EXPECT_CALL(*comm_, SetDriveMode(::testing::_)).WillRepeatedly(::testing::Return(kTimeOut));
  joint_->write();

  EXPECT_GT(ExtractValue(joint_->export_state_interfaces(), "connection_error_rate"), 0.0);
}

TEST_F(GripperActiveJointTest, WriteParameter) {
  auto command_handles = joint_->export_command_interfaces();
  SetCommandValue("writer/command_index", 119.0, command_handles);
  SetCommandValue("writer/value", 42.0, command_handles);
  SetCommandValue("writer/has_command", 1.0, command_handles);
  SetCommandValue("writer/trial_num", 0.0, command_handles);

  EXPECT_CALL(*comm_, GetCommandName(::testing::_)).WillRepeatedly(::testing::Return("const_velocity_igain"));
  EXPECT_CALL(*comm_, WriteControlTableItem(::testing::_, ::testing::_, ::testing::_))
      .WillRepeatedly(::testing::Return(kSuccess));

  joint_->write();
}

// Check parameter reading
TEST_F(GripperActiveJointTest, ReadParameter) {
  auto command_handles = joint_->export_command_interfaces();
  SetCommandValue("reader/command_index", 119.0, command_handles);
  SetCommandValue("reader/value", 42.0, command_handles);
  SetCommandValue("reader/has_command", 1.0, command_handles);
  SetCommandValue("reader/trial_num", 0.0, command_handles);

  EXPECT_CALL(*comm_, GetCommandName(::testing::_)).WillRepeatedly(::testing::Return("const_velocity_igain"));
  EXPECT_CALL(*comm_, ReadControlTableItem(::testing::_, ::testing::_)).WillRepeatedly(::testing::Return(kSuccess));

  joint_->read();
}

// Test for GripperObserverJoint
class GripperObserverJointTest : public ::testing::Test {
 protected:
  void SetUp() override;

  bool IsInterfacePresent(const std::vector<hardware_interface::StateInterface>& interfaces,
                          const std::string& interface_name);

  JointParameters params_;
  std::shared_ptr<ObserverCommunicationMock> comm_;

  std::shared_ptr<GripperObserverJoint> joint_;
};

void GripperObserverJointTest::SetUp() {
  params_ = JointParameters();
  params_.joint_name = "test_joint";
  params_.reduction = 2.0;
  params_.position_offset = 0.3;
  params_.default_drive_mode = 21.0;
  params_.velocity_limit = 0.2;
  params_.motor_to_joint_gear_ratio = 4.0;
  params_.torque_constant = 5.0;
  params_.motor_id = 6;

  comm_ = std::make_shared<ObserverCommunicationMock>();
  joint_ = std::make_shared<GripperObserverJoint>(comm_, params_);
}

bool GripperObserverJointTest::IsInterfacePresent(
    const std::vector<hardware_interface::StateInterface>& interfaces,
    const std::string& interface_name) {
  for (const auto& iface : interfaces) {
    if (iface.get_interface_name() == interface_name) {
      return true;
    }
  }
  return false;
}

TEST_F(GripperObserverJointTest, StartNormal) {
  // GripperObserverJoint's start calls ActiveJoint::start(),
  // Then initializes present_dob_ and present_rtob
  joint_->start();

  // Initialization check
  EXPECT_DOUBLE_EQ(ExtractValue(joint_->export_state_interfaces(), "present_dob"), 0.0);
  EXPECT_DOUBLE_EQ(ExtractValue(joint_->export_state_interfaces(), "present_rtob"), 0.0);
}

// Check if GripperObserverJoint correctly exports the interface
TEST_F(GripperObserverJointTest, ExportInterfaces) {
  auto state_interfaces = joint_->export_state_interfaces();
  auto command_interfaces = joint_->export_command_interfaces();

  // Basic interface of ActiveJoint + present_dob, present_rtob
  EXPECT_TRUE(IsInterfacePresent(state_interfaces, hardware_interface::HW_IF_POSITION));
  EXPECT_TRUE(IsInterfacePresent(state_interfaces, hardware_interface::HW_IF_VELOCITY));
  EXPECT_TRUE(IsInterfacePresent(state_interfaces, hardware_interface::HW_IF_EFFORT));
  EXPECT_TRUE(IsInterfacePresent(state_interfaces, "present_dob"));
  EXPECT_TRUE(IsInterfacePresent(state_interfaces, "present_rtob"));
  EXPECT_GT(command_interfaces.size(), 0);
}


// Check increase/decrease of ConnectionError
TEST(ConnectionErrorTest, ConnectionErrorRate) {
  auto connection_error = std::make_shared<ConnectionError>();
  auto interfaces = connection_error->export_state_interfaces("test_joint");
  ASSERT_EQ(interfaces.size(), 1);

  const auto interface = std::move(interfaces[0]);
  double temp_value = 0.0;
  ASSERT_TRUE(interface.get_value(temp_value));
  EXPECT_DOUBLE_EQ(temp_value, 0.0);

  connection_error->Update(kTimeOut);
  double epsilon = 0.0;
  ASSERT_TRUE(interface.get_value(epsilon));
  EXPECT_GT(epsilon, 0.0);

  connection_error->Update(kTimeOut);
  ASSERT_TRUE(interface.get_value(temp_value));
  EXPECT_DOUBLE_EQ(temp_value, 2.0 * epsilon);

  for (int i = 0; i < 1.0 / epsilon; ++i) {
    connection_error->Update(kTimeOut);
  }
  ASSERT_TRUE(interface.get_value(temp_value));
  EXPECT_DOUBLE_EQ(temp_value, 1.0);

  connection_error->Update(kSuccess);
  ASSERT_TRUE(interface.get_value(temp_value));
  EXPECT_DOUBLE_EQ(temp_value, 1.0 - epsilon);

  for (int i = 0; i < 1.0 / epsilon; ++i) {
    connection_error->Update(kSuccess);
  }
  ASSERT_TRUE(interface.get_value(temp_value));
  EXPECT_DOUBLE_EQ(temp_value, 0.0);
}

}  // namespace hsrb_robot_hardware

int main(int argc, char** argv) {
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
