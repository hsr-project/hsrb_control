'hsrb_angle_sensors_alignment'
===============================

概要
-------------

HSR-Bでは、関節の角度の再現性確保のために，首関節や昇降などは一度既定の位置に移動させ
そこで関節角度を同期し直す必要がある。これは設定に従ってそのサービスを呼び出すノードである。

サービスが呼び出されると以下の動作を行う．XXXは関節名を表す．
1. `hsrb/hw_config/motor_settings/XXX/need_alignment`が`True`の関節を取得
2. `hsrb/hw_config/motor_settings/XXX/alignment_pos`を取得
3. `hsrb/hw_config/motor_settings/XXX/alignment_mode`に変更する.
4. `joint_state`を取得し，`need_alignment`が`True`な関節を`alignment_pos`に遷移，`/hsrb/xxx_controller/follow_trajectory`アクションを呼び出し
5. `initialize_actuator_encorder`を呼ぶ
6. `hsrb/hw_config/motor_settings/XXX/default_drive_mode`に変更
7. 終了


インタフェース
-------------

## Services

### `syncronize_joints(tmc_control_msgs/SyncronizeJoints)`

このサービスを呼ぶと概要に示した流れで関節の同期が行われる．成功するとSuccessにTrueが
失敗するとFalseが戻る．

## Services Called

### `/hsrb/drive_mode_controller/change_drive_mode(tmc_control_msgs/ChangeDriveMode)`

関節のDriveModeを変更するサービス．

### `/hsrb/sync_joint_and_actuator_position(tmc_control_msgs/SyncJointAndActuatorPosition)`

モータ軸エンコーダと関節軸エンコーダの同期を行うサービス．

## Subscribed Topics

### `/hsrb/joint_states(seonsor_msgs/JointState)`

関節角度．指定されていない関節の目標値を知るために必要．

## Action Published Topics

### `/hsrb/XXX_controller/follow_joint_trajectory(control_msgs/FollowJointTrajectoryGoal)`

目標関節角度に遷移させるAction.

## Parameters

パラメータは`hsr_bringup/params/hsrb_hw_config.yaml`にて設定する．

### `hsrb/hw_config/motor_settings/XXX/need_alignment(bool, default: "false")`

その関節を同期させるか否か？

### `hsrb/hw_config/motor_settings/XXX/alignment_pos(double, default: "0.0")`

その関節の同期を行う関節位置[rad] or [m].

### `hsrb/hw_config/motor_settings/XXX/alignment_mode(int, default: "8")`

関節の同期位置まで動かす際の専用drive_mode．

### `hsrb/hw_config/motor_settings/XXX/drive_mode(int, default: "0")`

関節の動作drive_mode．同期が終わるとこのモードに遷移．







