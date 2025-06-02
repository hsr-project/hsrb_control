#! /usr/bin/env python
# Copyright (c) 2025 TOYOTA MOTOR CORPORATION
# All rights reserved.
# Redistribution and use in source and binary forms, with or without
# modification, are permitted (subject to the limitations in the disclaimer
# below) provided that the following conditions are met:
# * Redistributions of source code must retain the above copyright notice, this
#   list of conditions and the following disclaimer.
# * Redistributions in binary form must reproduce the above copyright notice,
#   this list of conditions and the following disclaimer in the documentation
#   and/or other materials provided with the distribution.
# * Neither the name of the copyright holder nor the names of its contributors may be used
#   to endorse or promote products derived from this software without specific
#   prior written permission.
# NO EXPRESS OR IMPLIED LICENSES TO ANY PARTY'S PATENT RIGHTS ARE GRANTED BY THIS
# LICENSE. THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
# "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO,
# THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
# ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
# LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
# CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE
# GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION)
# HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
# LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT
# OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH
# DAMAGE.
# -*- coding: utf-8 -*-
u"""Node test for angle_sensors_alignment"""

import os

import threading

import unittest
import unittest.mock

from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from control_msgs.action import FollowJointTrajectory

from hsrb_angle_sensors_alignment_msgs.action import AlignAngleSensors

from launch import LaunchDescription
from launch_ros.actions import Node

import launch_testing

import pytest

import rclpy

from rclpy.action import ActionClient, ActionServer
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy

from sensor_msgs.msg import JointState
from tmc_control_msgs.msg import ExxxDriveMode
from tmc_control_msgs.srv import ChangeExxxDriveMode
from tmc_control_msgs.srv import InitActuatorEncorder


@pytest.mark.launch_test
def generate_test_description():
    config = os.path.join(
        get_package_share_directory('hsrb_angle_sensors_alignment'),
        'test',
        'test_config.yaml')

    alignment_node = Node(
        package='hsrb_angle_sensors_alignment',
        executable='angle_sensors_alignment_node',
        name='angle_sensors_alignment',
        namespace='hsrb',
        parameters=[config],
        output='screen'
    )
    return LaunchDescription([
        alignment_node,
        launch_testing.actions.ReadyToTest()
    ])


TRANSFER_TIME = 1.0


class TestAngleSensorsAlignmentNode(unittest.TestCase):
    init_actuator_mock = unittest.mock.Mock()
    change_mode_mock = unittest.mock.Mock()
    arm_trajectory_mock = unittest.mock.Mock()
    head_trajectory_mock = unittest.mock.Mock()
    joint_state = JointState()

    @classmethod
    def setUpClass(cls):
        u"""Preparation of mocks for service, publisher, and action"""
        if not rclpy.ok():
            rclpy.init()
        cls.node = rclpy.create_node('test_angle_sensors_alignment_node')
        cls.action_node = rclpy.create_node('test_angle_sensors_alignment_action_node')
        cls.node.get_logger().error(' start test_angle_sensors_alignment_node')

        cls.init_act_service = cls.node.create_service(
            InitActuatorEncorder,
            '/initialize_actuator_encorder',
            cls.init_actuator_mock)
        cls.change_mode_service = cls.node.create_service(
            ChangeExxxDriveMode,
            '/change_drive_mode',
            cls.change_mode_mock)

        cls.arm_action = ActionServer(
            cls.node,
            FollowJointTrajectory,
            '/arm_trajectory_controller' + '/follow_joint_trajectory',
            execute_callback=cls.arm_trajectory_mock)

        cls.head_action = ActionServer(
            cls.node,
            FollowJointTrajectory,
            '/head_trajectory_controller' + '/follow_joint_trajectory',
            execute_callback=cls.action_head_succeeded)

        qos_profile = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1
        )

        cls.joint_state_pub = cls.node.create_publisher(
            JointState, '/joint_states', qos_profile)
        cls.executor = rclpy.executors.MultiThreadedExecutor()
        cls.executor.add_node(cls.node)
        cls.executor_thread = threading.Thread(
            target=cls.executor.spin, daemon=True)
        cls.executor_thread.start()
        u"""Test if align is called in the correct sequence"""
        cls.align_client = ActionClient(
            cls.action_node,
            AlignAngleSensors,
            "/hsrb/align_angle_sensors")
        cls.align_client.wait_for_server(timeout_sec=2.0)

        cls.align_client1 = ActionClient(
            cls.action_node,
            AlignAngleSensors,
            "/hsrb/align_angle_sensors")
        cls.align_client1.wait_for_server(timeout_sec=2.0)

    def setUp(self):
        u"""Mock generation and return value setting"""
        TestAngleSensorsAlignmentNode.init_actuator_mock.reset_mock()
        TestAngleSensorsAlignmentNode.change_mode_mock.reset_mock()
        TestAngleSensorsAlignmentNode.arm_trajectory_mock.reset_mock()
        TestAngleSensorsAlignmentNode.head_trajectory_mock.reset_mock()
        TestAngleSensorsAlignmentNode.init_actuator_mock.side_effect = self.init_actuator
        TestAngleSensorsAlignmentNode.change_mode_mock.side_effect = self.change_mode
        TestAngleSensorsAlignmentNode.arm_trajectory_mock.side_effect = self.action_arm_succeeded

        self.joint_state.name = \
            ['alignment_joint1', 'alignment_joint2', 'non_alignment_joint']
        self.joint_state.position = [0.1, 0.2, 0.3]
        self._lock = threading.Lock()

    def change_mode(self, request, response):
        response.success = self.change_mode_result
        return response

    def init_actuator(self, request, response):
        response.success = True
        return response

    def action_head_succeeded(goal_handle):
        result = FollowJointTrajectory.Result()
        result.error_code = FollowJointTrajectory.Result().SUCCESSFUL
        goal_handle.succeed()
        return result

    def action_arm_succeeded(self, goal_handle):
        result = FollowJointTrajectory.Result()
        result.error_code = FollowJointTrajectory.Result().SUCCESSFUL
        goal_handle.succeed()
        return result

    # Called upon receiving the response of align_angle_sensors
    def action_align_angle_sensors_response(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            return
        # Retrieval of results
        self.result_future = goal_handle.get_result_async()
        self.result_future.add_done_callback(
            self.action_align_angle_sensors_result)
        return
    # Called upon receiving the result of align_angle_sensors

    def action_align_angle_sensors_result(self, future):
        self.align_angle_sensors_response = future.result().result
        print(self.align_angle_sensors_response)
        return

    # Called upon receiving the abort of align_angle_sensors
    def action_align_angle_abort(self, future):
        self.align_angle_sensors_response = future.result().result
        return

    def test_align_success(self):
        u"""Test if align is called in the correct sequence"""
        # Arbitrary loop (publish joint)
        for var in range(0, 20):
            self.joint_state_pub.publish(
                self.joint_state)
        self.change_mode_result = True
        goal = AlignAngleSensors.Goal()
        future = self.align_client.send_goal_async(goal)
        future.add_done_callback(self.action_align_angle_sensors_response)
        self.align_angle_sensors_response = None

        while rclpy.ok():
            rclpy.spin_once(self.action_node)
            if future.done():
                goal_status = future.result()
                print(goal_status)
                if (goal_status.status != GoalStatus.STATUS_UNKNOWN) and \
                   (goal_status.status != GoalStatus.STATUS_EXECUTING):
                    if self.align_angle_sensors_response is not None:
                        break

        self.assertTrue(self.align_angle_sensors_response.success)

        # Mode change invocation check
        expect_first_mode_call = ChangeExxxDriveMode.Request()
        expect_first_mode_call.drive_mode_request.drive_modes = [
            ExxxDriveMode(joint='alignment_joint1', value=8),
            ExxxDriveMode(joint='alignment_joint2', value=2)]
        expect_second_mode_call = ChangeExxxDriveMode.Request()
        expect_second_mode_call.drive_mode_request.drive_modes = [
            ExxxDriveMode(joint='alignment_joint1', value=5),
            ExxxDriveMode(joint='alignment_joint2', value=3)]

        mode_calls = [unittest.mock.call(expect_first_mode_call, ChangeExxxDriveMode.Response(success=True)),
                      unittest.mock.call(expect_second_mode_call, ChangeExxxDriveMode.Response(success=True))]
        TestAngleSensorsAlignmentNode.change_mode_mock.assert_has_calls(
            mode_calls)

        # InitActuatorEncoder invocation check
        expect_init_act_call = InitActuatorEncorder.Request()
        expect_init_act_call.joint_names = ['alignment_joint1',
                                            'alignment_joint2']

        # NOTE: There's a vibration issue with machine number 34, so _align_joint_and_actuator is commented
        # out, thus skipping the verification
        # self.init_actuator_mock.assert_called_once_with(
        #    expect_init_act_call, InitActuatorEncorder.Response(success=True))

    def test_align_fail_on_change_mode(self):
        u"""Failure test in change_mode"""
        # Arbitrary loop (publish joint)
        for var in range(0, 20):
            self.joint_state_pub.publish(
                self.joint_state)
        self.change_mode_result = False
        goal = AlignAngleSensors.Goal()
        future = self.align_client.send_goal_async(goal)
        future.add_done_callback(self.action_align_angle_sensors_response)
        self.align_angle_sensors_response = None

        while rclpy.ok():
            rclpy.spin_once(self.action_node)
            if future.done():
                goal_status = future.result()
                if (goal_status.status != GoalStatus.STATUS_UNKNOWN) and \
                   (goal_status.status != GoalStatus.STATUS_EXECUTING):
                    if self.align_angle_sensors_response is not None:
                        break
        self.assertFalse(self.align_angle_sensors_response.success)

    def test_align_fail_on_init_act(self):
        u"""Failure test in init_act"""
        def action_arm_aborted(goal_handle):
            result = FollowJointTrajectory.Result()
            result.error_code = FollowJointTrajectory.Result().GOAL_TOLERANCE_VIOLATED
            goal_handle.abort()
            return result

        # Arbitrary loop (publish joint)
        for var in range(0, 20):
            self.joint_state_pub.publish(
                self.joint_state)
        TestAngleSensorsAlignmentNode.arm_trajectory_mock.side_effect = action_arm_aborted
        self.change_mode_result = False
        goal = AlignAngleSensors.Goal()
        future = self.align_client.send_goal_async(goal)
        future.add_done_callback(self.action_align_angle_sensors_response)
        self.align_angle_sensors_response = None
        while rclpy.ok():
            rclpy.spin_once(self.action_node)
            if future.done():
                goal_status = future.result()
                if (goal_status.status != GoalStatus.STATUS_UNKNOWN) and \
                   (goal_status.status != GoalStatus.STATUS_EXECUTING):
                    if self.align_angle_sensors_response is not None:
                        break
        self.assertFalse(self.align_angle_sensors_response.success)
