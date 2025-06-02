`joint_diagnostics`
===============================================================================

概要
------
HSR-Bの各関節のダイアグを発行するクラスについて説明する．


クラス構成
--------------

### `JointDiagnosticHandle`

発行されるダイアグの元になる情報を保持するクラス．
このオブジェクト１つが１つの関節の情報を持っている．
ros-controlの*Handleを意識している．


### `JointDiagnosticStatus`

diagnostic_msgs/DiagnosticStatusを作成するためのクラス．
このオブジェクト１つで1つの関節のdiagnosticを作成できる．


### `AlarmStatusLatch`

Exxxサーボのエラーステータス，ワーニングステータスをラッチするクラス．


### `JointDiagnosticsPublisher`

各関節のダイアグを発行するクラス．
複数の'JointDiagnosticsHandle'を持ち，全ての関節のダイアグを一括して発行する．

#### 振る舞い等に関する情報

* 関数SetStartTimeで設定された時間以降，一定周期でダイアグが発行される．
  設定されない場合，コンストラクタが呼び出された時間が使われる．
* エラー情報，ワーニング情報はラッチされる．関数Updateが呼ばれるごとに保存され，
  ダイアグが発行されるごとにリセットされる．

#### 発行されるエラー・ワーニング

* hsrb_comms/ExxxErrorCategoryで定義されているエラー
* hsrb_comms/ExxxWarningCategoryで定義されているワーニング
* 通信エラー率が閾値以上でエラー（"Frequent connection error"）
* 通信エラー率が０でない場合ワーニング（"Occasionally connection error"），
  ただし，上記のエラーが優先される

#### 発行されるトピック

* (rootノードハンドルのnamespace)/diagnostics (diagnostic_msgs/DiagnosticArray):
  全ての関節のダイアグ情報．含まれる情報に関しては
  'JointDiagnosticsHandle'を参照すること．