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
u"""angle_sensors_alignment Joint angle position adjustment

An action to synchronize joint encoders and motor encoders at a specific position
Provide a node.

In HSR-Beetle, to ensure reproducibility of joint angles, neck joints and elevation, etc. are once moved to a predefined position
Therefore, it is necessary to resynchronize the joint angles. This is the node that calls the service according to the settings.

When the service is called, the following operations are performed. (joint_name) represents the joint name.
1. Obtain joints for which (joint_name).need_alignment is True
2. Obtain (joint_name).alignment_pos
3. Change to (joint_name).alignment_mode
4. Retrieve joint_state, replace joints for which need_alignment is True with alignment_pos,
   Call /xxx_controller/follow_trajectory action
5. Call initialize_actuator_encoder. * In machine No. 34, it causes vibration, so it is currently commented out
6. Change to (joint_name).default_drive_mode
7. If any of these sequences fail, return False; if all succeed, return True
"""
import threading
import time

from action_msgs.msg import GoalStatus
from control_msgs.action import FollowJointTrajectory

from hsrb_angle_sensors_alignment_msgs.action import AlignAngleSensors

import rclpy
from rclpy.action import (
    ActionClient,
    ActionServer,
    GoalResponse
)

from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from tmc_control_msgs.msg import ExxxDriveMode
from tmc_control_msgs.srv import ChangeExxxDriveMode
from tmc_control_msgs.srv import InitActuatorEncorder
from trajectory_msgs.msg import JointTrajectoryPoint

TRANSFER_TIME = 1.0


class AngleSensorAlignmentError(Exception):
    def __init__(self, value):
        self.value = value

    def __str__(self):
        return repr(self.value)


class AngleSensorsAlignment(Node):
    u"""A class that provides the encoder synchronization service"""

    def __init__(self, node_name, executor):
        u"""Parameter retrieval and action, topic setting

        Keyword argument:

        Returns: None
        """
        super().__init__(node_name)
        self._lock = threading.Lock()
        self._feedback = AlignAngleSensors.Feedback()
        self._result = AlignAngleSensors.Result()
        self._executor = executor
        qos_profile = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,  # Keep only the latest message
            depth=1  # Depth of history
        )
        self._joint_sub = self.create_subscription(
            JointState, '/joint_states', self._state_callback, qos_profile)

        self.declare_parameters(
            namespace='',
            parameters=[
                ('joints', ['alignment_joint1',
                 'alignment_joint2', 'non_alignment_joint']),
                ('head_trajectory_controller.joints', ['alignment_joint1']),
                ('arm_trajectory_controller.joints', ['alignment_joint2', 'non_alignment_joint'])])

        self._alignment_joints = {}
        all_joints = self.get_parameter('joints')
        for joint in all_joints.value:
            joint_param_prefix = joint
            self.declare_parameter(
                joint_param_prefix + '.need_alignment', False)
            need_alignment = self.get_parameter(
                joint_param_prefix + '.need_alignment')
            if not need_alignment.value:
                continue
            self.declare_parameter(
                joint_param_prefix + '.alignment_pos', 0.0)
            alignment_pos = self.get_parameter(
                joint_param_prefix + '.alignment_pos')
            self.declare_parameter(
                joint_param_prefix + '.alignment_drive_mode', 8)
            alignment_mode = self.get_parameter(
                joint_param_prefix + '.alignment_drive_mode')
            self.declare_parameter(
                joint_param_prefix + '.default_drive_mode', 5)
            default_drive_mode = self.get_parameter(
                joint_param_prefix + '.default_drive_mode')
            self._alignment_joints[joint] = \
                (alignment_pos.value, alignment_mode.value,
                 default_drive_mode.value)

        self.get_logger().debug(self._alignment_joints)
        self._alignment_action = ActionServer(
            self,
            AlignAngleSensors,
            'align_angle_sensors',
            goal_callback=self._align_goal_callback,
            execute_callback=self._align_callback)

    def _state_callback(self, joint_state):
        u"""Callback for joint_state. Just save it.

        Keyword argument:
        joint_state -- Received JointState message

        Returns: None
        """
        with self._lock:
            self._joint_state = joint_state

    def _change_mode(self, which_mode):
        u"""Function to change mode.

        Keyword argument:
        which_mode -- Mode to change

        Returns: None
        """
        change_drive_mode = self.create_client(
            ChangeExxxDriveMode, '/change_drive_mode')
        change_drive_mode.wait_for_service()
        drive_mode_request = ChangeExxxDriveMode.Request()
        drive_modes = []
        for joint_name, value in self._alignment_joints.items():
            drive_modes.append(
                ExxxDriveMode(joint=joint_name, value=value[which_mode]))
        drive_mode_request.drive_mode_request.drive_modes = drive_modes
        drive_mode_future = change_drive_mode.call_async(drive_mode_request)
        self.get_logger().info('drive mode change')
        self.executor.spin_until_future_complete(
            drive_mode_future, timeout_sec=1.0)
        drive_mode_result = drive_mode_future.result()
        self.get_logger().info('drive mode change comp')
        if drive_mode_result is None:
            raise AngleSensorAlignmentError('cannot change drive mode')
        if not drive_mode_result.success:
            raise AngleSensorAlignmentError('cannot change drive mode')

    def _align_joint_and_actuator(self):
        u"""Call the synchronization service for actuator encoders and joint encoders

        Keyword argument:

        Returns: None
        """
        init_actuator_encorder = self.create_client(
            InitActuatorEncorder, '/initialize_actuator_encorder')
        init_actuator_encorder.wait_for_service()
        init_actuator_encorder_request = InitActuatorEncorder.Request()
        init_actuator_encorder_request.joint_names = self._alignment_joints.keys()
        init_actuator_encorder_future = init_actuator_encorder.call_async(
            init_actuator_encorder_request)
        self.executor.spin_until_future_complete(
            init_actuator_encorder_future, timeout_sec=1.0)
        init_actuator_encorder_result = init_actuator_encorder_future.result()

        if init_actuator_encorder_result is None:
            raise AngleSensorAlignmentError('cannot init actuator encorder.')
        if not init_actuator_encorder_result.success:
            raise AngleSensorAlignmentError('cannot init actuator encorder.')

    def _change_to_alignment_pose(self, trajectory_controller):
        u"""Call the posture transition controller.

        Joints defined in alignment_joints are provided specified joint angles,
        Joints that are not defined are kept at current values

        Keyword argument:
        trajectory_controller -- Joint trajectory controller

        Returns: None
        """
        trajectory_client = ActionClient(
            self,
            FollowJointTrajectory,
            '/' + trajectory_controller + '/follow_joint_trajectory')
        self.get_logger().info('wait server')
        trajectory_client.wait_for_server()
        self.get_logger().info('wait server done')

        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = self.get_parameter(
            trajectory_controller + '.joints').value
        goal_point = JointTrajectoryPoint()
        for joint in goal.trajectory.joint_names:
            # If in alignment_joints, insert alignment_pos; otherwise, insert joint_state
            if joint in self._alignment_joints:
                goal_point.positions.append(self._alignment_joints[joint][0])
                goal_point.velocities.append(0.0)
                goal_point.accelerations.append(0.0)
            else:
                with self._lock:
                    joint_index = self._joint_state.name.index(joint)
                    goal_point.positions.append(
                        self._joint_state.position[joint_index])
                goal_point.velocities.append(0.0)
                goal_point.accelerations.append(0.0)
        goal_point.time_from_start = rclpy.duration.Duration(
            seconds=TRANSFER_TIME).to_msg()
        goal.trajectory.points.append(goal_point)

        trajectory_client_future = trajectory_client.send_goal_async(goal)
        trajectory_client_future.add_done_callback(
            self.alignment_pose_goal_response)

        self.alignment_pose_response = None
        while rclpy.ok():
            self.executor.spin_once(timeout_sec=1.0)
            if trajectory_client_future.done():
                goal_status = trajectory_client_future.result()
                if (goal_status.status != GoalStatus.STATUS_UNKNOWN) and \
                   (goal_status.status != GoalStatus.STATUS_EXECUTING):
                    if self.alignment_pose_response is not None:
                        break
            time.sleep(0.1)
        error_code = self.alignment_pose_response.error_code
        SUCCESS_CODE = FollowJointTrajectory.Result().SUCCESSFUL
        if error_code != SUCCESS_CODE:
            raise AngleSensorAlignmentError('trajectory has not been finished')
        trajectory_client.destroy()

    def alignment_pose_goal_response(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().info('Goal rejected :(')
            return
        self.get_logger().info('Goal accepted :)')
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self.alignment_pose_get_result)
        return

    def alignment_pose_get_result(self, future):
        result = future.result().result
        self.alignment_pose_response = result
        return

    def _align_callback(self, goal_handle):
        u"""/align_angle_sensor Callback for action

        Keyword argument:
        goal -- Goal of the action

        Returns: None
        """
        try:
            # Change drive mode
            self._feedback.percent_complete = 0.0
            goal_handle.publish_feedback(self._feedback)
            self._change_mode(1)
            self._feedback.percent_complete = 20.0
            goal_handle.publish_feedback(self._feedback)

            self._change_to_alignment_pose('head_trajectory_controller')
            self._feedback.percent_complete = 40.0
            goal_handle.publish_feedback(self._feedback)

            time.sleep(TRANSFER_TIME)

            self._change_to_alignment_pose('arm_trajectory_controller')
            self._feedback.percent_complete = 60.0
            goal_handle.publish_feedback(self._feedback)
            time.sleep(TRANSFER_TIME)

            # NOTE: It causes vibration in machine No. 34.
            # self._align_joint_and_actuator()
            self._feedback.percent_complete = 80.0
            goal_handle.publish_feedback(self._feedback)

            self._change_mode(2)
            self._feedback.percent_complete = 100.0
            goal_handle.publish_feedback(self._feedback)

            result = AlignAngleSensors.Result()
            result.success = True
            self.get_logger().info('Alignment success')
            goal_handle.succeed()
            return result

        except AngleSensorAlignmentError:
            result = AlignAngleSensors.Result()
            result.success = False
            goal_handle.abort()
            self.get_logger().error('Alignment Failed')
            return result

    def _align_goal_callback(self, goal_request):
        return GoalResponse.ACCEPT
