`hsrb_robot_hardware`
===============================================================================


概要
-------------------------------------------------------------------------------

HSR-Bのリアルタイム制御を実現するためパッケージ。
`ros-control`と、Linuxのリアルタイムプロセス機構を利用している。


開発者
----------------------------

- 落合亮吉(`akiyoshi_ochiai@mail.toyota.co.jp`)



`hsrb_robot_hardware`ノード
-------------------------------------------------------------------------------

リアルタイム制御ループの中心となるノード。

`HsrbHW`クラスにHSR-B固有の制御コードが、
`hw_main.cpp`にリアルタイム制御ループのコードがある。
リアルタイム制御ループはtmc_realtime_tools::RunRealtimeLoopを使用する．

### 角度等の定義

act_xxx: e99等のファームから送られる出力軸角度。
motor_xxx: motorの角度。
jnt_xxx: 関節の角度。


### ROSインターフェース

#### 出版するトピック

- `diagmsg : diagnostic_msgs/DiagnosticArray`

    診断メッセージを発行する．

#### 購読するトピック

なし

#### サービス

基本的に`hardware_interface::ControllerManager`が提供するサービスがそのまま公開されている。

- `list_controllers`

    コントローラを列挙する。

- `list_controller_types`

    コントローラの型を列挙する。

- `load_controller`

    コントローラを読み込む。

- `unload_controller`

    コントローラを無効化する。

- `switch_controller`

    読み込んでいるコントローラと新しいコントローラを入れ替える。

- `reload_controller_libraries`

    コントローラのライブラリファイルを再読み込みする。

- `joints_servo : tmc_msgs/SetServo`

    全軸サーボをON/OFFする.

- `get_control_table : tmc_msgs/XXX`

    任意のコントロールテーブルの値を取得

- `~sync_joint_and_actuator : tmc_control_msgs/SyncJointAndActuatorPosition`

  アクチュエータの角度を関節の角度に同期させる．非線形補正デーブルのない
  関節のrepeatbility確保のために呼ぶ必要がある．

#### パラメータ

- `control_table_package : string`

    control_tableのパッケージ名. default: exxx_control_table

- `control_table_path : string`

    control_tableのパス.

- `hw_config/cycle_time : double`

    制御間隔[s] default: 0.01

- `exxx_network/timeout : double`

    RS485通信のタイムアウト[s] default : 0.002

- `hw_config/connection_error_check_cycle : int`

    通信エラー率を算出する通信回数.制御のループ数ではない. default : 1000

- `hw_config/tolerance_connection_error_rate : double`

    通信エラーを許容する割合.いずれかの軸で超えるとサーボをロック. default : 0.3

- `hw_config/cycle_over_warn_tolerance : double`

   リアルタイムループの警告が出る超過率. default : 0.1

- `hw_config/cycle_over_warn_tolerance : double`

   リアルタイムループがエラーになって止まる超過率. default : 0.4

- `hw_config/cycle_over_time_tolerance : double`

   リアルタイムループを超過とみなす時間[s]. default : 0.00001

- `~lock_motor_control_on_error : bool`

    エラーが起きたときに指令の更新をやめるか？ Trueでlock. default : true

- `hw_config/joints : string[]`

    利用する関節の名前のリスト

- `hw_config/motor_settings/(joint_name)/motor_id : int`

    exxxアンプのID．

- `hw_config/motor_settings/(joint_name)/default_drive_mode : int`

    exxxアンプのデフォルト制御モード．次のどれかを入れる．
    0:no\_control, 1:voltage, 2:current, 3:velocity, 4:position,
    5:position\_and\_velocity, 6:velocity(avago), 7:position\_and\_velocity(avago, avago)
    8:position\_and\_velocity(avago, mr). default: 0

- `(option)hw_config/motor_settings/(joint_name)/position_control_vmax : double`

    位置速度制御時の速度最大値[rad/s or m/s]. default: 0.1[rad/s or m/s].

- `(option)hw_config/motor_settings/(joint_name)/position_offset : double`

    関節角度のオフセット[rad or m]. 実際の角度=アクチュエータ角度 + position_offset. default: 0.0[rad or m].

- `(option)hw_config/motor_settings/(joint_name)/reduction : double`

    関節角度の比率. 実際の角度=アクチュエータ角度 / reduction. default: 1.0

- `(option)hw_config/motor_settings/need_zero_calibration : bool`

    起動時のキャリブレーションが必要かどうか？これがtrueの軸は起動時のゼロ点キャリブレーションを行う．

- `(option)hw_config/motor_settings/zero_calibration_position : double`

    起動時ゼロキャリブレーションが必要な軸の固定位置[rad or m]．default: 0.0[rad or m].

- `(option)hw_config/motor_settings/(joint_name)/max_velocity : double`

    関節の最大角速度（速度制御の指令値を決める際に適応され，位置制御の際には速度最大値になる）[rad/s] default: 0.1

- `(option)hw_config/motor_settings/(joint_name)/max_acceleration : double`

    関節の最大角加速度（速度制御の指令値を決める際に適応される）[rad/s^2] default: 0.1　

- `(option)hw_config/motor_settings/(joint_name)/driver_type : string`

    ファームの種類. arm: アーム用, wheel: 車輪用, gripper: グリッパ用 default: arm

- `(option)hw_config/motor_settings/(joint_name)/is_active_joint : bool`

    能動軸の場合Trueにする．default: True

### dynamic_reconfigure

ゲイン，インピーダンス等のパラメータはdynamic_reconfigureに対応する．(Todo(terada): realtime safeか確認)

### エラー時の挙動

ROS_ERRORを発行する．
通信異常やエラーが起きた際は全ての関節をサーボロックする．
通信異常は一定の割合を越えて通信が失敗したときにエラーと判定する．

### ワーニングの挙動

またROS_WARNを発行する．

### 起動時の挙動

起動はまず全軸と通信し，ctrltbl.hのmd5があっているか確認する．
ctrltbl.hのパラメータは、ファイル(control_table.csv)に記載されている．
そのファイルは、バージョンごとにディレクトリ(${CATKIN_PACKAGE_SHARE_DESTINATION}/control_tables/[version]/)で管理されている．
ディレクトリを特定するためのパケージ名はcontrol_table_packageパラメータで指定される．
md5が一致しているバージョンのファイルを自動選択する．
ただし~/.control_table/control_table.csvがある場合はそれを優先する．
全ての軸でコントロールテーブルのバージョンが同じでない場合は失敗とする．
失敗したら，エラーを表示して終了．
パラメータサーバーからパラメータを全て読み込み各軸に設定．

`HsrbHW`クラス
------------------------------------------------

`hardware_interface::RobotHW`を継承し、各種ハードウェアインターフェースを`hardaware_interface::ControllerManager`に公開する。

### 公開するハードウェアインターフェース

- `hardware_interface::JointStateInterface`

- `hardware_interface::PositionJointInterface`

- `hardware_interface::VelocityJointInterface`

- `tmc_hardware_interface::ServoStateInterface`

- `tmc_hardware_interface::ServoStateInterface`

- `tmc_hardware_interface::ExxxDriveModeInterface`

- `hsrb_hardware_interface::HrhGripperInterface`

リアルタイム制御ループ
------------------------------------------------
### メモリロック

メモリのスワップアウトを防止。

### RTプロセス化

スケジューラを`SCHED_FIFO`にして、優先度を最大にする。

### ループ内

以下の順で呼び出し。

- `HsrbHW::Read()`
- `hardware_interface::ControllerManager::update()`
- `HsrbHW::Write()`


参考
-------------------------------------------------

- [ros-controls](https://github.com/ros-controls/)
