# DRAGON XY位置制御 PIDゲイン探索（毎試行新規起動版・v9）

2027-01-02｜GitHub [kyoji28/aerial_interaction の dev/interaction](https://github.com/kyoji28/aerial_interaction/tree/dev/interaction/pid_expression/scripts/gain_range_search) のコミット [5e5ce09](https://github.com/kyoji28/aerial_interaction/commit/5e5ce09a6b11f0fc4a0f88f17ca8fc92b859308a) を基に作成。

**シミュレーション専用。** XY探索・基準軌道・合否基準は従来のv8を継承する。DRAGONのC++コード、launchファイル、既存軌道、既存実験データには手を加えない。

## 1. 配置・実行

既存の `pid_expression/scripts/gain_range_search/` をこのディレクトリ一式で置き換える。基準軌道 `../trajectory/asym_loop_3d.py` は既存ファイルをそのまま使う。

ROS/Gazeboの普段の開発環境をsourceしたターミナルで実行する。Python 3、PyYAML、rospy、dynamic_reconfigure、rosbag、gazebo_msgs、aerial_robot_msgs、dragonなど従来の依存関係が必要。Gazeboやroscoreの手動起動は不要。

```bash
cd ~/ros/human_robot_interaction_ws/src/aerial_interaction/pid_expression/scripts/gain_range_search
python3 -m unittest discover -v
python3 run_search.py --stage full --plan
```

新規版では最初にbaseline、次にpilotを確認する。

```bash
python3 run_search.py --stage baseline --gui on
python3 run_search.py --stage pilot --gui on
```

pilotで3回の基準確認後に4つの代表条件が探索される。極端なゲインの不合格は想定内。確認できたらfullを実行する。

```bash
python3 run_search.py --stage full --gui on --confirm-full
```

`--confirm-full` は全343条件を探索することの明示確認。GUIは既定でon、速度は1倍。 `--gui off` はGUIなし。

## 2. 1試行の流れ

1. 新しいPythonプロセス・専用roscore・Gazebo/DRAGONを起動し、基準ゲイン、URDF、物理設定、必要なトピック・サービスと時計を確認。
2. 機体形状設定、アーミング、離陸。共通原点 (0, 0, 1) m を指令し、基準ホバリング判定を1回実施。
3. rosbag記録開始とnav購読接続を確認。現在の原点指令を1回再送して記録し、探索対象XYゲインへ切り替える。
4. 事前ホバリング1秒＋既存3次元軌道（12 Waypoint・2秒間隔）＋事後ホバリング5秒、計28シミュレーション秒を評価する。早期不合格時には終了する。
5. 探索ゲインと記録品質を検証して判定結果・rosbagを保存。**着陸・基準ゲイン復元・復旧だけの飛行はしない。** 専用Gazebo/DRAGON、roscore、試行プロセスを終了。
6. 自動起動したすべての生存プロセスが終了し、ROS master用11321・Gazebo master用11351の両ポートを解放したことを確認する。確認後3実秒以上経過してから、新規環境で次の試行を開始する。

起動そのもののクラッシュを根絶するものではない。Gazebo Classic側の不具合を避けられない場合に制限付きで再起動するための構成。異なるプロセスグループの子・孫を含め、探索が起動した固有トークンを継承するプロセスだけを回収する。外部のROS/Gazeboへ接続したり、名前だけを理由に強制停止したりしない。

## 3. 起動失敗と飛行判定不能は区別

config.yamlの主な設定：

| 項目 | 既定値 | 意味 |
|---|---:|---|
| startup_attempts | 3 | 起動完了前の失敗時、同じ試行番号で初回＋2回まで起動 |
| max_retries | 2 | 起動完了後の判定不能時、同じ繰り返し番号で初回＋2回まで飛行試行 |
| restart_wait | 3.0 | 全終了確認から次の起動までの最小実秒 |
| timeout.startup | 60 | roscore・Gazeboそれぞれの起動待ち上限（実秒） |
| timeout.worker_wall | 600 | 1起動試行全体の実時間上限。通信の無応答などでも無限に待たない |
| repetitions | 3 | 同一ゲインで3回の有効試行をすべて合格したら採用 |

- 起動完了前：起動タイムアウトやクラッシュなら完全終了後に再起動。3回とも失敗した場合は探索を中断し、同一条件を未評価として残す。起動失敗自体をPIDゲインの判定不能回数として消費しない。
- 起動完了後：離陸・ホバリング・ROS通信・計測・rosbag等の環境異常は「判定不能」。タグ付きプロセスを全終了し、同じPID条件・繰り返し番号を新しい試行番号でやり直す。3回とも判定不能なら条件を判定不能として記録し、次の探索条件へ。基準確認の場合は停止する。
- 有効な評価で不合格ならその条件を除外し、残りの繰り返しは省略する。
- プロセスが残る、ポートが解放されない等で終了確認できない場合は安全のため停止。次のGazeboは起動しない。
- 空き容量不足、設定不一致、手動中断などもログを残す。強制終了等の後は所有情報が一致する残存プロセスを次回起動時に回収する。

## 4. 判定・探索条件（v8から維持）

- XY候補値：Kp=[0,1,3.6,8,16,32,50]、Ki=[0,0.03,0.1,0.5,2,10,20]、Kd=[0,0.4,1.6,4,12.8,25.6,50]。全343組合せ。
- 基準XY=(3.6,0.03,4)、固定Z=(2.8,1.2,2.8)、Roll/Pitch=(15,0.3,5)、Yaw=(10,0.3,5)。
- 基準ホバリング：HOVER_STATE、原点に対する各軸位置偏差0.20 m以内、傾斜角・Yaw誤差各0.15 rad以内、各軸並進速度0.15 m/s以内、各軸角速度0.30 rad/s以内、関節偏差0.04 rad以内。連続1秒成立、待ち上限30シミュレーション秒。
- 評価中の経路逸脱：現在と直前の線分（有限線分）への3次元最短距離0.6 mを超える状態が連続1.5秒以上で不合格。傾斜角・Yaw誤差はそれぞれ30度超過が連続1.5秒以上で不合格。CoGが地面以下または飛行状態異常は不合格。
- 最終位置：評価開始から27～28秒の固定窓で、最終目標点からの3次元距離が全サンプルで0.4 m以内。計測窓の延長なし。
- サンプル間隔、指令遅延の上限は各0.10シミュレーション秒。計測欠損は判定不能。各軸偏差は参考指標として記録する。
- 記録トピック・ゲイン反映確認・固定設定の検証を維持。最初の異なるWaypoint前の不合格でもnavを収録できるよう、既に指令中の原点をゲイン変更前に再送する（評価軌道・指令時刻は変更しない）。

## 5. 保存先と中断・再開

`~/ros/human_robot_interaction_ws/data/YYYY-MM-DD/pid_range_search_xy_<stage>_<gui|headless>_<速度>x_<時分秒>/` に自動生成。同一名があれば連番を使う。 `--label` で任意の短い実験名を付けられる。

| ファイル | 内容 |
|---|---|
| experiment_log.csv | 全試行・再試行の判定、指標、起動回数、bagパス |
| xy_gain_results.csv | ゲイン組合せ単位の集計 |
| accepted_xy_gain_combinations.csv | 3回合格した組合せ |
| startup_attempts.jsonl | 各起動・再起動・終了確認・エラーの記録 |
| hover_diagnostics.jsonl | 基準ホバリングの診断（試行番号＋起動試行番号） |
| experiment_config.yaml / runtime_config.yaml | 設定・軌道・実装ハッシュ、実際の設定 |
| dragon_parameters.yaml / robot_description.urdf | 実験モデルの情報 |
| rosbag/trial_XXXX.bag | 各試行の記録 |
| process_logs/trial_XXXX_start_YY_gazebo.log | 起動試行ごとのGazebo/DRAGONログ |
| process_logs/trial_XXXX_start_YY_roscore.log | 起動試行ごとのroscoreログ |
| process_logs/trial_XXXX.log | rosbag記録プロセスのログ |
| process_logs/trial_XXXX_start_YY.*.yaml | 起動完了・試行結果の管理用記録 |

Ctrl+Cで中断し、専用プロセスの終了ログを確認する。新規版で作った同じ実験は次のコマンドで再開できる。

```bash
python3 run_search.py --resume /path/to/pid_range_search_xy_full_gui_1x_HHMMSS
```

保存済みの設定・軌道・実装のハッシュが一致する場合のみ再開する。**旧版のfullは新規版で再開せず、別の実験として開始する。** 途中でプログラムを中断しても、既存bag・CSVや以前の実験は削除しない。中断試行は新しい試行番号でやり直し、完了した条件は再実施しない。 `*.bag.active` は自動削除しない。

RViz再生は従来の `open_dragon_rviz.py` を維持。探索が終了してから、シミュレーション用roscoreを用意し、別ターミナルで実行する。

```bash
python3 open_dragon_rviz.py
# 別ターミナル（同じシミュレーション用ROS master）
rosbag play --clock /path/to/rosbag/trial_0001.bag
```

GUIなし高速化の補助 `compare_speed.py` も維持している。1倍を超えるfullは以前と同じく比較検証YAML（`--validated-speed`）が必要。今回の推奨はGUI on・1倍。

## 6. ファイルの役割

- run_search.py：探索順序、3回判定、ログ・再開、コマンドライン
- trial_supervisor.py：各試行の新規起動、起動再試行、完全終了確認
- ros_runner.py：1回のROS/Gazebo起動と飛行データ収集。試行専用Pythonプロセスとして実行
- ros_rpc.py：タイムアウト付きROSサービス呼び出し
- lifecycle.py：専用ポートとプロセスの所有管理
- core.py：判定基準と記録
- config.yaml：調整可能な設定
- test_*.py：ROSなしでの自動テスト

## 7. 検証範囲

Pythonの単体テスト、GitHub基準軌道での探索計画、Linuxの疑似子プロセス・両専用ポートを用いた起動失敗／起動後異常終了／残存子プロセス回収／再起動順序の確認を行った。実際のROS One/Gazebo環境はこの作成環境にないため、現地ThinkPadでbaseline→pilotの確認が必要。Segmentation fault自体を修正したわけではない。
