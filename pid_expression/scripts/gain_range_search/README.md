# DRAGON XY位置制御 PIDゲイン探索

2027-01-02｜v8（最終位置も3次元距離で判定）｜[Notion「データ収集範囲のゲイン探索」](https://app.notion.com/43c8374348cf80bbabb9f42a7ee610c3) の決定仕様に対応する初期実装。

**今回はXYの粗探索専用。実機・Z探索・境界細分化・6ゲイン同時探索は対象外。**
Pythonから専用のROS masterとGazeboを立ち上げるため、あらかじめGazeboを手動起動する必要はない。既存の制御器や基準軌道は変更しない。

## 1. 配置と準備

配布tar.gzには `gain_range_search/` 一式が入っている。旧版をgitで保存してから、次の場所へ配置する。旧データは変更しない。

```text
~/ros/human_robot_interaction_ws/src/aerial_interaction/pid_expression/
└── scripts/
    ├── trajectory/
    │   └── asym_loop_3d.py          # 既存ファイルをそのまま使用
    └── gain_range_search/
        ├── config.yaml
        ├── run_search.py
        ├── core.py
        ├── ros_runner.py
        ├── lifecycle.py
        ├── ros_rpc.py
        ├── compare_speed.py
        ├── open_dragon_rviz.py
        ├── test_core.py
        ├── test_ros_runner.py
        ├── test_lifecycle.py
        ├── test_presentation.py
        └── README.md
```

ThinkPadの既存のROS/Gazebo開発環境（ROS 1互換、Gazebo Classic 11）で実行する。普段通り、`jsk_aerial_robot_ws` と `human_robot_interaction_ws` 等のsetup.bashをsourceする。Python 3、PyYAML、rospy、dynamic_reconfigure、rosbag、gazebo_msgs、aerial_robot_msgs、dragon等の既存依存関係が必要。

```bash
cd ~/ros/human_robot_interaction_ws/src/aerial_interaction/pid_expression/scripts/gain_range_search
python3 -m unittest -v test_core.py test_ros_runner.py test_lifecycle.py test_presentation.py
python3 run_search.py --stage full --plan
```

`--plan` はROS/Gazeboを起動しない。候補値、343条件、1試行28シミュレーション秒を表示する。基準確認・再試行等は別に発生する。

## 2. 最初に試すコマンド

**いきなり全探索を実行しない。基準条件のみ、GUIありで確認する。**

```bash
python3 run_search.py --stage baseline --gui on
```

初回は基準XY=(3.6, 0.03, 4)、Z=(2.8, 1.2, 2.8) を実際のdynamic_reconfigureから読戻し、設定と一致することを確認する。基準条件を最大3回評価し、3回すべて合格しなければ自動停止する。ログとRVizを確認する。既定離陸高度は絶対world Z=1.0 m（既存 `BaseNavigator::startTakeoff()` は `setTargetPosZ(takeoff_height_)` を使用）。

別のROS masterへの誤接続防止のため、実行プログラム内で `ROS_MASTER_URI=http://127.0.0.1:11321`、`GAZEBO_MASTER_URI=http://127.0.0.1:11351` を設定し、専用roscoreを起動する。自分で起動したプロセスを停止する。ポートが使用中であれば停止する。ポートはconfigで変更できる。外部のROS環境や実機は使用しない。

### 小規模探索

```bash
python3 run_search.py --stage pilot --gui on
python3 run_search.py --stage pilot --gui off
```

基準確認3回の後、基準XYとconfigの3つの代表条件を探索する。極端なゲインが不合格になること自体は想定内。環境起因の判定不能と混同されていないかログを確認する。正常時は同じGazebo内で着陸と再離陸、環境異常や着陸不能時はPythonから関連launchを再起動する。基準ホバリングまで復旧できなければ停止する。

### 全343条件

小規模探索と中断・復旧・RViz再生を確認後にのみ実行する。

```bash
python3 run_search.py --stage full --gui off --confirm-full
```

Z、Roll/Pitch、YawのPIDおよびその他のコントローラ設定を固定。Z方向は探索しないが、基準軌道は既存の3次元軌道をそのまま使う。各試行で基準位置 (0,0,1) を共通原点とし、現在位置で再設定しない。

## 3. GUIなし高速実行

`--gui off` は描画を停止するだけで、既定の `--speed 1` は1倍相当（上限1000 step/s）で動く。高負荷時には実測RTFは1未満にもなる。

高速化は既存worldの物理刻み0.001 s、ODE設定、重力、制御周期・軌道時刻を維持し、Gazeboのmax_update_rateだけを上げる。指定速度は上限で、実際の速度を保証しない。無制限設定は行わない。

1. GUIなし、速度1のpilotを完了する。
2. まず1.5～2倍程度（追加の検証候補値）を試す。必要なら段階的に上げる。
3. 同一のゲイン条件について判定一致、最大経路逸脱・目標偏差・傾斜、最終維持、PID項、初期位置、指令遅延、計測間隔、rosbagのメッセージ欠落、実測RTFを比較する。rosbagから基準軌道と応答時系列も比較し、近い結果であることを人が確認する。単に採否が一致するだけでは等価とみなさない。
4. 比較に問題がない速度だけを使う。速度変更時は新しい実験フォルダを作る。大規模探索中の高速実行の判定不能は環境復旧後に停止し、調査を促す。

```bash
python3 run_search.py --stage pilot --gui off --speed 1
python3 run_search.py --stage pilot --gui off --speed 2
# コマンドの出力に記載された実験ディレクトリを指定する
python3 compare_speed.py /path/to/normal /path/to/fast --out comparison.yaml
# comparison.yaml と実際のrosbag/グラフを確認した後に承認ファイル作成
python3 compare_speed.py /path/to/normal /path/to/fast --out verified_speed.yaml \
  --approve --notes "比較した項目、許容した差・観測したRTFを記入"
python3 run_search.py --stage full --gui off --speed 2 --confirm-full \
  --validated-speed verified_speed.yaml
```

比較スクリプトは条件ごとの各指標の中央値・最小・最大、判定一致、判定不能や中断の有無をYAMLにまとめる。許容できる応答差の数値は未決定なので、自動的に高速条件を承認しない。基準条件の再現性も同様にログ内の `事前PID項` を比較する必要がある。

## 4. 判定・初期化

- 3回とも合格で採用、1回でも不合格なら即除外。残りは未試行。
- 計測欠落、初期化失敗、ゲイン設定失敗などは判定不能。初回＋最大1回の再試行。同じ繰り返し番号で2回判定不能なら条件を判定不能として残りを省略。有効な試行3回の採用条件は変更しない。
- 初期条件: world X/Y=0, Z=1、Baselink水平かつYaw=0、関節pitch=0/yaw=1.57、各軸位置0.20m、姿勢0.15rad、各軸速度0.15m/s・角速度0.30rad/s、各関節誤差0.04rad、これらをHOVER_STATEで連続1秒維持。
- 既存 `ControlBase::update()` はARM_OFFおよびTAKEOFF開始でresetを呼び、`PoseLinearController::reset()` は各PIDのresetを呼ぶ。この経路を利用し、積分項を強制ゼロにはしない。
- 離陸後の基準ホバリング判定は1回のみ。成立後にrosbagの記録を開始し、候補ゲインへ変更する。
- `PID.cfg` のreconfigure levelを既存C++側が `switch(level)` で処理するため3項を個別に送る。物理計算を一時停止して変更途中のゲインで飛行させず、readback成功後に再開。サーバーの読戻しは内部PIDの直接読出しと同義ではないため、debug PID項・挙動による確認をpilotで実施する。
- 設定後の事前1秒から、22秒の軌道と事後5秒まで監視。現在・直前の有限線分への3次元最短距離0.6m、傾斜・Yaw各30度のいずれかを連続1.5秒超過で不合格。飛行状態がHOVERから外れる、CoGが地面以下に到達する場合も即不合格。X/Y/Zの各軸目標偏差は記録するが軌道中の合否には使わない。
- 事後5秒の最後1秒（評価開始から27～28秒）は、最終目標点からの3次元距離が全計測サンプルで0.4m以内。最後の評価窓を延長しない。各軸偏差は参考記録のみ。速度RMS・オーバーシュートは独立判定にしない。
- 追加の計測品質基準はconfigの `sample_gap=0.1` 秒、`command_lateness=0.1` 秒。超えた場合は判定不能であり、ゲイン不合格ではない。高速度でデータを見落とさないための初期提案値。基準試行で妥当性を確認する。
- 飛行時の推力飽和はPID debug bagを通して後から確認する。飽和を直接計測する追加トピックは今回の記録8トピックに含めておらず、専用の飽和警告判定は未実装。

## 5. 保存先・中断・再開

```text
~/ros/human_robot_interaction_ws/data/YYYY-MM-DD/pid_range_search_xy_baseline_gui_1x_HHMMSS/
├── experiment_config.yaml                 # 設定、基準軌道、ハッシュ
├── experiment_log.csv                     # 1実行1行
├── xy_gain_results.csv                    # 条件別3回分の評価・採否
├── accepted_xy_gain_combinations.csv       # 全3回合格した条件のみ
├── robot_description.urdf
├── hover_diagnostics.jsonl                # ホバリング実測・未達項目・連続成立時間
├── runtime_config.yaml                    # 実設定、物理設定、コードcommit
├── dragon_parameters.yaml
├── reference_asym_loop_3d.py
├── rosbag/trial_0001.bag
└── process_logs/、gazebo_*.log、roscore.log
```

ログ列名・判定は日本語、UTF-8 BOM付きCSV。CSVを各試行の前後にアトミック更新し、試行番号は連番、既存bagは上書きしない。データ容量が2GiBを切った場合は停止対象となる。上限試行数の空き容量はpilotのbagサイズから別途見積もる。

Ctrl+Cで停止し、保存先を指定して再開する。

```bash
python3 run_search.py --resume ~/ros/human_robot_interaction_ws/data/YYYY-MM-DD/pid_range_search_xy_baseline_gui_1x_HHMMSS
```

再開時はstage、GUI、速度を含む保存設定をそのまま使う。コード・軌道・設定ハッシュ不一致時は停止。中断した試行は新しい試行番号で初期化からやり直す。既存の判定不能再試行数、完了試行、除外済み条件は引き継ぐ。異常停止で残った `*.bag.active` は削除しない。手動で `rosbag reindex` する場合もコピーに対して行い、元データを残す。

## 6. RViz再生の確認

実際に記録されたURDFと8トピック（nav, cog/odom, flight_state, debug/pose/pid, joint_states, baselink/odom, tf, tf_static）を利用する。Gazeboを再起動する必要はない。実験プログラム停止後、別の端末でシミュレーション用ROS masterを用意する（実機と接続しない）。例：

```bash
# 各端末で同じROS_MASTER_URIを設定。既存実機用masterとは分離する。
export ROS_MASTER_URI=http://127.0.0.1:11322
export ROS_IP=127.0.0.1
roscore -p 11322
```

別端末（同じ環境変数に設定）：

```bash
RUN=/path/to/pid_range_search_...
rosparam set /use_sim_time true
python3 -c 'import rospy,sys; rospy.set_param("/dragon/robot_description", open(sys.argv[1]).read())' "$RUN/robot_description.urdf"
rviz
```

RVizのFixed Frameは `world`、RobotModelのRobot Descriptionは `/dragon/robot_description` を指定する。TF表示も追加する。さらに別端末で（同じROS_MASTER_URIを指定し、RUN変数も設定）：

```bash
rosbag info "$RUN/rosbag/trial_0001.bag"
rosbag play --clock "$RUN/rosbag/trial_0001.bag"
```

同じROS masterにライブの制御器・robot_state_publisher等を起動して記録TFと競合させない。TF prefix、static TF、meshのpackageパスは実際のモデルに依存するため、全リンクの再生をpilotで必ず確認する。

## 7. 既存コードとの対応

確認ブランチは両リポジトリの `dev/interaction`。

- [asym_loop_3d.py](https://github.com/kyoji28/aerial_interaction/blob/dev/interaction/pid_expression/scripts/trajectory/asym_loop_3d.py): WAYPOINTS、2秒間隔、事前1秒・事後5秒、FlightNav WORLD_FRAME/COG/POS_VEL_MODE、yaw NO_NAVIGATION（基準ホバリングを作るときだけPOS_MODE）。実行時に定数をASTから読み、元ファイルのハッシュを保存。
- [PID.cfg](https://github.com/kyoji28/jsk_aerial_robot/blob/dev/interaction/aerial_robot_control/cfg/PID.cfg) / [pose_linear_controller.cpp](https://github.com/kyoji28/jsk_aerial_robot/blob/dev/interaction/aerial_robot_control/src/control/base/pose_linear_controller.cpp): Kp/Kd 0–50、Ki 0–20、4軸群の名前、ゲインを1項ずつ変更する必要性、PID初期化。
- [base.h](https://github.com/kyoji28/jsk_aerial_robot/blob/dev/interaction/aerial_robot_control/include/aerial_robot_control/control/base/base.h): ARM_OFF/TAKEOFFでのreset。
- [robot_interface.py](https://github.com/kyoji28/jsk_aerial_robot/blob/dev/interaction/aerial_robot_base/src/aerial_robot_base/robot_interface.py) / state_machine.py: flight state定数、離着陸・関節指令トピック、タイムアウト。
- [bringup.launch](https://github.com/kyoji28/jsk_aerial_robot/blob/dev/interaction/robots/dragon/launch/bringup.launch)、FullVectoringControlConfig.yaml、NavigationConfig.yaml、Servo.yaml: quad / v1_5_202601、初期ゲイン、基準高度・関節角度。
- [state_estimation.cpp](https://github.com/kyoji28/jsk_aerial_robot/blob/dev/interaction/aerial_robot_estimation/src/state_estimation.cpp): CoG/Baselink odomをworld座標で発行し、getVelの並進速度を使用。Twistの速度を一般的なbody-frame規約でさらに回転させない。
- [empty.world](https://github.com/kyoji28/jsk_aerial_robot/blob/dev/interaction/aerial_robot_simulation/gazebo_model/world/empty.world): 物理刻み0.001s、update rate 1000。

## 8. 初期実装時の検証結果・残項目

**2026-12-22、ROS/Gazeboのないクラウド環境で実装・確認。Ubuntuの実行機は接続されていないため実シミュレーション未実行。**

確認済み：
- Python構文チェック。
- 既存GitHubのasym_loop_3d.pyを使った計画表示: 343条件・1,029有効試行・28秒。
- unittest 15件すべて成功（グリッド、姿勢、基準ホバリング、閾値持続、最終窓、欠測、飛行状態、早期除外・3回採用、再試行上限、途中再開、既存bag重複回避）。

未確認：
- 現行ROS環境でのlaunch引数・サービスの実動作、各トピックの実メッセージ周期、実際のゲイン更新、基準PID項の再現性、離着陸・復旧、実bag収録、RViz全リンク再生。
- 高速化に対する計測精度・RTF・運動応答の比較。許容最大速度は未決定。
- 実際のROS処理を含む中断復旧テストと全343条件の実行。

**最初の実行では基準条件だけをGUIありで実行し、問題が出たらその時点のターミナル出力、experiment_log.csv、gazebo_*.log、roscore.logを確認して修正する。**


## 9. v2の変更点（2026-12-22）

初回の実行ログで、DRAGONの離陸・HOVER_STATE遷移は成功した一方、基準ホバリングの判定がタイムアウトした。さらに旧Gazeboが終了し切らない状態で再起動して "SpawnModel: Failure - model name dragon already exist." が発生した。

- 基準ホバリング条件は変更していない。各位置・速度・姿勢・角速度・関節角度・飛行状態の値と許容値、条件の連続成立時間、未達サンプル累積数、サンプル欠落をターミナルと hover_diagnostics.jsonl に記録する。PID debugの位置目標も可能な場合は表示する。
- 基準ホバリング条件が未成立でも通信が正常で飛行状態がHOVERなら、まず着陸で復旧を試す。着陸できない場合のみ再起動。
- Linux /proc の一意な起動トークンで同じ起動から派生したプロセスを識別し、ROS launchの親にSIGINTを送った後、子・孫プロセスの終了を確認する。必要な場合だけ同じトークンを継承したプロセスを終了させる。Gazebo専用ポートが解放されたことを確認した上で再起動する。以前のv1で起動して残っているプロセスは新しいトークンを持たないので、新コードでは終了させない。
- 旧実験ディレクトリに書き足さず、新規baselineとして実行する（実装ハッシュが変更されたため）。
- 確認済み: 旧15件と診断・別プロセスグループの子プロセス終了・ポート解放確認の3件、計18件のテスト。ROS/Gazeboの実行確認は引き続き未実施。

実行前に専用ポートが残っていないか確認する。

```bash
ss -ltnp | grep -E ':(11321|11351)'
```

出力がある場合は該当プロセスを確認する。実機・別のシミュレーションのプロセスを一括終了しない。出力がなければ基準条件の試験を開始する。


## 10. v3：PID探索専用環境の終了・再起動・異常停止後の自動回収

環境分離は維持（既定：ROS master 11321、Gazebo master 11351）。通常のROS master、通常のGazebo、他人が起動したプロセスには干渉しない。実験ゲイン・閾値は変更していない。

- 通常終了・Ctrl+C・SIGTERM時は、rosbag、Gazebo/DRAGONのroslaunch、roscoreの順に終了する。終了要求を受けてから子・孫プロセスの終了と専用ポート両方の解放まで確認する。完了メッセージが出るまで待つ。
- roslaunchの再起動は古いGazeboプロセスの終了とGazebo用ポート解放を確認してから行う。
- 今回の探索だけにランダムな所有IDを割り当て、子孫に環境変数として継承する。Linuxの一時的なPID番号の一致だけでプロセスを停止することはない。
- 実行前に所有IDと専用ポートをユーザーの `~/.local/state/dragon_xy_pid_search/`（XDG_STATE_HOMEが設定されていればその下）に記録する。kill -9などでPython本体が強制終了されてその場で終了処理ができなかった場合も、新しい起動時に所持IDと両ポートが一致する以前の探索プロセスだけを回収する。所有記録なしのプロセスがポートを占有している場合は安全のため停止する。v1/v2の残存プロセスはこの所有記録を持たないため、初回は手動で確認・終了が必要な場合がある。
- 専用ポートの排他ロックにより、同じ専用ポートを使う探索が同時に2つ起動することを防止。ポートは設定ファイル記載値を使用。
- 新しいコードでは、正常終了時に「PID探索用Gazebo・ROSノード・roscoreの終了、両専用ポートの解放を確認」と表示する。終了確認に失敗した場合は終了コード2とし、次回の回収のため所有記録を維持する。
- SIGKILLや電源断では終了処理自体が呼ばれない。実行中にプロセスが絶対に残らないことを保証するものではなく、起動時の安全な回収と終了確認を追加したもの。異常時に無関係なGazeboをkillall等で停止しない。
- 旧版から更新後は実装ハッシュが違うため、新しいbaselineとして開始する。config.yamlは元の設定を維持してよい。
- オフラインテスト22件に合格。別セッションの子プロセス終了、プロセスを残した管理プログラムの強制終了と次回回収、ポート解放、別プロセスの保護、排他ロックを確認済み。実機のUbuntu上のROS/Gazeboでのテストは未実施。


## 11. v4：判定不能時の試行上限・基準ホバリング角速度の見直し

- 判定不能時、同一繰り返し番号の初回を含めて最大2回（再試行1回）。2回とも判定不能の場合は条件を判定不能として残りの繰り返しを実施しない。採用には有効試行3回すべて合格が必要で、1回でも不合格になった時点で除外する仕様は変更しない。基準条件の打ち切りが確定した場合は不要な復旧飛行を追加しない。
- config.yamlのmax_retriesを2から1へ変更し、コード側の設定検証と再開・再試行上限テストを更新。
- ログにおいて基準位置・姿勢・速度がおおむね安定しているにもかかわらず角速度の微小変動により、30秒内の連続成立が0.25秒程度に留まっていた。安定後の表示値として0.1268 rad/sが観測された。初期のyaw整定中には0.6671 rad/sも観測されたが、これは安定状態として認めない。
- 各軸の角速度許容値を0.05から0.20 rad/s（約11.5度/s）へ変更。位置・姿勢・並進速度・関節角度および連続2秒の条件は維持。瞬間的に許容範囲外なら連続成立時間はリセット。候補ゲインによる軌道中・事後の採否閾値は変更していない。
- 起動時に上限回数と基準ホバリング角速度上限を表示する。v3までのconfig.yamlをそのまま使うとmax_retriesの検証に失敗するため、v4のconfig.yamlを使うか、独自設定を保持したままmax_retries: 1、hoverのangular_velocity: 0.20へ変更する。
- 新しいbaseline実験として開始する。24件のROSなしテストを確認。実際のGazeboでの基準ホバリング成立は再検証が必要。


## 12. v5：基準ホバリング判定の追加変更

ユーザー指定に従い、基準ホバリングの位置誤差（各軸）0.10m、姿勢誤差（傾斜・yawそれぞれ）0.10rad、並進速度（各軸）0.10m/sとした。角速度0.20rad/s、関節角度誤差0.04rad、連続2秒と30秒タイムアウトは維持する。候補ゲイン評価中の判定閾値は変更しない。判定不能時の上限も初回を含め最大2回のまま。v5は全ファイルを更新して新規baselineを実行する。テスト25件に合格したが、ROS/Gazebo上の実際の判定成立は未検証。


## 13. v6：保存先の命名と実行ログの簡潔化

基準ゲインの3回の有効試行はv5で合格し、専用環境の正常終了と両ポート解放もユーザーの実行ログで確認された。v6では実験条件・ゲイン候補・採否判定・再試行・Gazebo起動終了方式は変更せず、命名と端末表示だけを変更する。

### 実験フォルダ

日付別フォルダは維持し、名称を次の規則にする。

```text
pid_range_search_xy_<baseline|pilot|full>_<gui|headless>_<速度設定>x_<時分秒>[_任意の実験名]
```

例：
- pid_range_search_xy_baseline_gui_1x_144508
- pid_range_search_xy_pilot_headless_1x_151000
- pid_range_search_xy_full_headless_2x_160000（速度2倍を検証済みの場合）
- pid_range_search_xy_baseline_gui_1x_145000_初期条件確認

速度は設定上限の表示であって実測RTFではない。実測値はCSVに記録する。任意の実験名は省略可能。40文字以内の英数字、日本語、_、-で指定し、空白は_に変換する。

```bash
python3 run_search.py --stage baseline --gui on --label 初期条件確認
```

同じ名称が存在する場合は_02、_03のような連番を追加して上書きしない。experiment_config.yamlにも実験フォルダ名、指定ラベル、開始日時を保存する。既存の実験フォルダは自動変更しない。再開する場合は既存のフォルダ名を指定し、--labelは指定しない。実装ハッシュが異なるv5以前の未完了実験への追記は行わない。

### ターミナル表示

起動時は探索段階・条件数・GUI・設定速度・保存先を表示する。詳細な候補一覧は--planで確認可能。最大有効試行数、判定不能時の実行上限、基準ホバリング角速度上限、ホバリング詳細の定期的な正常値表示は省略する。ただし設定そのものはexperiment_config.yamlに保存する。

各試行では開始/成立/完了・未達条件・最終判定を表示する。正常なホバリングでは開始と成立の2行のみ。未達の計測項目があるときには最大2シミュレーション秒間隔で該当項目の計測値・許容値を表示する。タイムアウト時は累積未達回数と最長成立時間を表示する。詳細なCoG位置、姿勢、速度、PID位置目標、時間、欠測等は引き続きhover_diagnostics.jsonlおよびrosbag・CSVに保存する。

```text
試行1 | 基準条件確認 | XY: Kp=3.6, Ki=0.03, Kd=4.0 | 1回目
[離陸準備] 開始
[離陸] 開始
[離陸] 完了
[基準ホバリング] 開始
[基準ホバリング] 成立
[rosbag] 記録開始
[記録開始後の基準ホバリング] 開始
[記録開始後の基準ホバリング] 成立
[ゲイン設定] 反映確認完了
[事前ホバリング] 開始
[基準軌道] 開始
[事後ホバリング] 開始
[事後ホバリング] 完了
[rosbag] 保存・確認完了
[着陸] 開始
[着陸] 完了（モータ停止）
[判定] 合格：全判定条件を満たした
```

31件のROSなしテストに合格（新規追加は命名・重複回避・ラベル検証・正常時のログ抑制・未達表示・タイムアウト表示など）。このバージョンの実ROS/Gazebo環境での動作は要確認。

## 基準ホバリング判定の緩和・探索フローの簡略化（v7以前の変更）

- 基準ホバリング判定を2回から1回に変更。
- 離陸後、基準ホバリング成立を確認してから
  rosbagの記録を開始し、探索対象ゲインに変更する。
- 初期目標位置は (0.0, 0.0, 1.0) m を維持する。
- 基準ホバリング判定閾値を以下に変更する。
  - 各軸位置偏差：0.20 m
  - 姿勢角偏差：0.15 rad
  - 各軸並進速度：0.15 m/s
  - 各軸角速度：0.30 rad/s
  - 関節角度偏差：0.04 rad
  - 連続成立時間：1.0 s
- 探索対象ゲインの合否判定基準は変更しない。

## 14. v7：経路最短距離による判定（2027-01-02）

最新の13ファイルを基に修正。XYゲイン候補、初期位置、基準ホバリング判定1回、rosbag、ゲイン切り替え、プロセス復旧、最終位置の判定、軌道と指令タイミングを維持する。

### 方法Bと設定

`config.yaml` の `limits.path_distance: 0.6` [m] を暫定値として採用する。旧 `limits.position` は廃止。CoG位置 p（world座標）から、現在の指令Waypoint P_i に向かう線分 [P_(i-1), P_i] および1つ前の線分 [P_(i-2), P_(i-1)] のうち近い方への距離を求める。無限直線ではなく有限線分とする。

線分 [A,B] に対する射影係数 u と距離 d は次式。uを0～1へ制限する。

    u = clip(((p-A)・(B-A)) / ||B-A||^2, 0, 1)
    d = ||p - (A + u(B-A))||

A=B のときは点Aへの距離（u=0）。各軸偏差ではなく3次元ユークリッド距離を使う。

- 事前1秒および最初のWaypointは原点 P_0=(0,0,1) への距離。
- P_1 指令後は P_0→P_1、以降は現在と直前の線分。指令送信のシミュレーション時刻（既存コードのstamp）で窓を更新し、受信サンプル時刻に対応する窓を選ぶ。コントローラが実際に指令を受け取った厳密な時刻までは計測しない。
- 同じWaypointが続く場合、指令を再送しない従来の動作を維持しつつ、区間番号は更新する。
- 最終Waypoint指令後の事後5秒も最後の2線分を使用する。最後2秒の各軸±0.15mの最終位置判定は独立して維持。
- d > 0.6 m が連続0.5シミュレーション秒以上なら不合格（理由: 経路逸脱連続超過）。距離が閾値以下のサンプルで持続タイマをリセット。区間が変わっても距離超過が継続すればリセットしない。
- 傾斜角・Yaw各30度の連続0.5秒超過、飛行状態と地面到達の即時判定は従来どおり。
- 計測時刻の欠測基準や指令遅延、判定不能時の再試行上限も従来どおり。

### CSV

従来の最大X/Y/Z目標偏差は参考指標として保存し、以下をexperiment_log.csvに追加する。

| 列 | 内容 |
|---|---|
| 最大経路逸脱_m | 評価中の最短経路距離の最大値 |
| 経路逸脱連続超過最大_s | 経路距離だけの最大連続超過時間（受信サンプルによる評価） |
| 最大経路投影進捗_m | 最近接点の原点からの累積経路長座標の最大値。参考値、合否には使わない |

閾値超過詳細はJSONの3項目（経路逸脱、傾斜角、Yaw誤差）として、各超過区間の開始・終了シミュレーション秒（評価開始基準、継続中は終了null）を記録する。旧版の5要素配列から変更した。compare_speed.pyでも新指標を比較する。

本判定は、同じ時刻の指令位置に厳密に追従することではなく、近傍の経路内に留まることを優先する。区間の進捗不足やコーナーカット、経路の一部未通過を完全には検出できない。投影進捗も実際に通過した距離の証明ではない。0.6mが適切かはbaseline・pilotのrosbagと最大経路逸脱を確認して調整する。

### 更新・確認

旧版とは判定方法・ログ形式・実装ハッシュが異なるため、旧実験のresumeは行わず新規baselineを実行する。既存データは比較用として保持する。

```bash
python3 -m unittest -v test_core.py test_ros_runner.py test_lifecycle.py test_presentation.py
python3 run_search.py --stage baseline --gui on --label path_distance_06
# baselineで3回合格し、ログと軌道を確認した後
python3 run_search.py --stage pilot --gui on --label path_distance_06
```

ROSなしのテスト44件に合格。うち有限線分、3次元距離、経路窓、重複Waypoint、指令遅延時刻、連続超過、最終位置・姿勢・飛行状態判定、CSVの検証を追加・更新した。疑似時刻によるSession.trajectoryの統合テストも含む。実際のGazeboでの新しい判定の動作と採否は未検証。


## 15. v8：最終位置の3次元距離判定（2027-01-02）

v7のpilot検証済みコード（ユーザーが共有した最新版）に対し、案Cを適用する。位置制御性能の最適化ではなく飛行が成立する範囲で動作特性を比較するため、過度に厳密な整定は要求しない。一方、応答が遅すぎて所定時間内に最終地点付近へ戻れない条件は除外する。

### 判定

- 経路逸脱：現在・直前の有限線分への3次元最短距離0.6mを連続1.5秒超過で不合格。
- 傾斜・Yaw各30度の連続1.5秒超過、飛行状態異常・地面到達判定、初期化・記録・復旧は変更しない。
- 最終位置：最終目標点 p_f=(0,0,1) [m] に対するCoG位置 p の距離 d_f=||p-p_f||_2 を各サンプルで計算。ゲイン変更から27～28秒（最後の1秒）の全サンプルで d_f <= 0.4m を満たせば最終位置条件成立。閾値と等しい場合は許容し、1サンプルでも超えれば最終位置条件不成立。最終窓の前後のサンプルはこの判定対象外（経路・姿勢判定は評価中有効）。
- 最終窓は時間固定。元の事前1秒、軌道22秒、事後5秒、計28秒は変更しない。収束待ちによる延長なし。
- 計測品質の従来条件（最大計測間隔・窓端の欠落許容0.1秒、最終窓2サンプル以上）を維持。最終窓が欠落すれば判定不能（他の先行不合格がなければ）。受信サンプルでの判定であり、サンプル間の連続位置を保証するものではない。
- 最終位置への到達確認であり、速度ゼロ、安定静止、全Waypoint通過を保証する判定ではない。

設定は `limits.final_position: 0.4`（球の半径[m]。旧版では各軸閾値だったため注意）、`limits.final_hold: 1.0`（秒）。`limits.exceed_seconds: 1.5` を維持する。`final_hold` は最大計測間隔より長く5秒未満とする。

### 記録

旧来の最終X/Y/Z偏差および維持窓最大X/Y/Z偏差は参考指標として保存する。新たに以下の2列をexperiment_log.csvへ追加する。

| 列 | 内容 |
|---|---|
| 最終位置距離_m | 最終維持窓内の最後の有効サンプルでの3次元距離 |
| 最終維持窓最大距離_m | 最終維持窓内の3次元距離の最大値 |

各軸の最大偏差を足し合わせて距離を計算するのではなく、同一時刻の3軸偏差から計算した距離の最大値を使う。最終窓へ到達しなかった試行は空欄、途中終了の場合は観測済みの参考値を記録し、窓の計測が不十分なら最終維持判定は未完了となる。compare_speed.pyも新指標を比較する。

旧版との設定・実装・CSV形式の違いにより、旧実験をresumeせず新規baseline/pilotで検証する。実際のGazeboはローカル実行機で再確認する。

### オフライン検証

- Python構文確認、ROSなしの52件のテストに合格。距離の閾値境界、3軸合成、各軸最大値を合成しないこと、窓の始端・終端、欠測、CSV保存を検証。
- 上述の実験設定に加え、テスト用として (exceed_seconds, final_position, final_hold)=(0.5, 0.3, 0.5)、(1.0, 0.5, 2.0) でも52件に合格。配布設定は (1.5, 0.4, 1.0)。
- 2027-01-02のv7 pilotのTrial 8・9のCoG Odometryヘッダ時刻から最終1秒を再計算。Trial 8は最大0.400676m・最終0.315249mで新基準でも不合格。Trial 9は最大0.056405m・最終0.026803mで最終位置条件成立。Trial 7は経路逸脱により早期終了したため最終窓はない（元ログでは不合格）。Odometryヘッダ時刻での経路連続超過は1.496秒、元のオンライン記録は1.500秒。時刻差と早期終了のため、このbagからオンライン判定の完全な再現はできない。
- 既存rosbag再計算は位置のオフライン検証であり、実オンライン処理の受信時刻や姿勢・飛行状態の完全再現ではない。新しい設定での全pilot実行は未実施。
