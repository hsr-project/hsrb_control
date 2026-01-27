概要
=============================
* ロボットが環境に衝突した時、バンパー検知によるロボット動作を提供する。
* ロボット動作パターンをサービスで切り替える。
* `非常停止`は衝突したときにロボットの動作停止、復帰機能を提供する。
* `後退`は衝突したときに再衝突を防ぎつつ動き続けることを目的としている。

開発関係者
================
* 高岡 豊 (非常停止:hsrb_bumper)
* 橋本 拓 (後退:hsrb_bumper_back)
* 片岡 巧貴 (モード切り替え: hsrb_bumper_node, MFボタン復帰: hsrb_bumper_reset_by_mf_button)

ノードの振る舞い
================
hsrb_bumper_node
------------------
* バンパー検知によるロボット動作パターンを切り替えるサービスを提供する
* バンパー検知モードの`run`という関数を無限ループさせて動作を実行する
* base_f_bumper_sensorとbase_r_bumper_sensorのSubscriberを用意し各バンパー検知モードに購読結果を渡す
* 現在の状態はdiagnosticsで確認できる

ロボット動作パターン
===============
hsrb_bumper_stop
--------------------
* バンパースイッチ(Front or Rear)がOnのとき、HSRB全軸サーボロックする
* control_managerのswitch_controllerサービスでコントローラをStopさせる
* bumper/resetサービスで復帰（コントローラをStart）する

hsrb_bumper_back
--------------------
* バンパースイッチ(Front or Rear)がOnのとき、指定秒数前の位置に後退する
* バンパー接触時に仮想オブジェクトを設置する
* 仮想オブジェクトは一定時間経過すると消滅する
* 自律移動中の場合は後退が完了すると、再び自律移動を開始する

hsrb_bumper_reset_by_mf_button
-------------------------------
* マルチファンクションボタンが押されると復帰（コントローラをStart）する
* hsrb_bumper_stopを継承しているため、基本機能はhsrb_bumper_stopに準ずる
* バンパー検知していないと、復帰の指令は送られない

インターフェース(hsrb_bumper_node)
===================================
### Published Topics ###
* `diagnostics`(`diagnostic_msgs/DiagnosticArray`) : OK -> 正常(待機)状態, WARN -> バンパーON状態, ERROR -> 異常状態

### Subscribed Topics ###
* `base_f_bumper_sensor`(`std_msgs/Bool`) : FrontバンパーがOnかどうか
* `base_r_bumper_sensor`(`std_msgs/Bool`) : RearバンパーがOnかどうか

### Services ###
* `set_bumper_mode`(`tmc_control_msgs/SetBumperDetectionMode`) : 'モジュール名/クラス名'の文字列を指定してバンパー接触時の挙動を切り替える

### Parameters ###
* `~bumper_mode`(string default: stop) : バンパー検知モードの名前
* `~bumper_mode_name/stop`(string default: hsrb_bumper.hsrb_bumper_stop/HsrbBumperStopNode) : バンパー検知すると非常停止するモードのモジュール名/クラス名
* `~bumper_mode_name/back`(string default: hsrb_bumper.hsrb_bumper_back/HsrbBumperBackNode) : バンパー検知すると後退するモードのモジュール名/クラス名


インターフェース(hsrb_bumper_stop)
================
### Services Called ###
* `hsrb/controller_manager/switch_controller`(`controller_manager/SwitchController`) : ROSコントローラの状態を切り替えるサービス

### Services ###
* `bumper/reset`(`std_srvs/Empty`) : 停止状態のコントローラを再スタートさせるサービス

### Parameters ###
* `~enable_emergency_stop`(Bool default:false) : trueならバンパー接触時に非常停止する。\[Bool\]
* `~target_controller_list`(string[] default:['omni_base_controller','head_trajectory_controller','arm_trajectory_controller','gripper_controller']) : reset時に開始するコントローラのリスト
* `~stop_target_controller_list`(string[] default:`~target_controller_list`と同じ) : バンパー検知時に停止対象とするコントローラのリスト

インターフェース(hsrb_bumper_back)
================
### Subscribed Topics ###
* `global_pose`(`geometry_msgs/PoseStamped`) : ロボットの現在位置を取得

### Published Topics ###
* `hit_bumper_object`(`sensor_msgs/PointCloud2`) : バンパー接触時に生成する仮想オブジェクトをpublishするトピック

### Action Clients ###
* `/omni_base_controller/follow_joint_trajectory`(`control_msgs/FollowJointTrajectoryAction`) : バンパー接触時にロボットを後退させる
* `/head_trajectory_controller/follow_joint_trajectory`(`control_msgs/FollowJointTrajectoryAction`) : バンパー接触時にheadの動作をキャンセルする
* `/arm_trajectory_controller/follow_joint_trajectory`(`control_msgs/FollowJointTrajectoryAction`) : バンパー接触時にarmの動作をキャンセルする
* `/gripper_controller/follow_joint_trajectory`(`control_msgs/FollowJointTrajectoryAction`) : バンパー接触時にgripperの動作をキャンセルする

### Parameters ###
*  `~cancel_controller_list`(string[] default:[]) :キャンセルするtrajectoryコントローラーのリスト\[follow_joint_trajectory\]
* `~is_set_illusion_object`(bool default:true) : 仮想オブジェクトを設置する\[bool\]
* `~illusion_object_radius`(double default:0.03) : 仮想オブジェクトの半径\[m\]
* `~illusion_object_split_num`(int default:30) : 仮想オブジェクトを構成する点の数\[個\]
* `~illusion_object_delete_time`(int default:30) : 仮想オブジェクトを保持する時間\[sec\]
* `~arch_shape_object`(bool default:false): trueならバンパー接触時に設置される仮想オブジェクトをバンパーに沿うような円弧形にする\[bool\]
* `~bumper_binarization`(bool default:false) : trueならバンパー接触時に設置される仮想オブジェクトを進行方向に関わらず、衝突したバンパー側に設置する\[bool\]
* `~to_illusion_object_distance`(double default:0.7) : bumper_binarizationがtrueのときの、HSRから仮想オブジェクトまでの中心間距離\[m\]
* `~back_to_x_second_base_potition`(double default:1.0) : バンパー接触時に何秒前の台車位置に戻るか指定する\[sec\]
* `~back_takes_time`(int default:3) : 後退にかける時間を指定する\[sec\]

インターフェース(hsrb_bumper_reset_by_mf_button)
================
### Subscribed Topics ###
* `switch_input`(`std_msgs/Bool`) : マルチファンクションボタンのON/OFFを取得する。True -> ON状態, False -> OF状態
