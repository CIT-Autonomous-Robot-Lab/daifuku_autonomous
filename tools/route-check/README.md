# 順路の模擬検査

サイトの計画地図と順路を使って standalone VI を起動します。2D地図から模擬スキャンを
作り、速度指令を積分して次の姿勢を返します。実機・LiDAR・速度平滑化・Gazeboは使いません。
模擬到達は、実機での到達や障害物との通過余裕を保証しません。

## 実行

実機のROSグラフから隔離するため、ネットワークなし・デバイス割り当てなしのDockerで実行します。
ROS 2 Humbleの `rclpy`、Nav2メッセージ、NumPy、PyYAMLと、同じ環境でビルドした
`vi_planner` のインストール先が必要です。Git LFSの地図を取得してから実行してください。

リポジトリのルートで、`VI_INSTALL` をVIの `vi_ros2_ws/install` の絶対パスに置き換えます。
次の例では津田沼のWP0からWP2を連続して試します。元の地図・設定・順路は読み取り専用です。

```bash
VI_INSTALL=/absolute/path/to/value_iteration3/vi_ros2_ws/install
OUT=$(mktemp -d)
docker run --rm --network none --user "$(id -u):$(id -g)" \
  -v "$OUT:/check" -v "$PWD/src:/source:ro" \
  -v "$VI_INSTALL:/vip:ro" -v "$PWD/tools/route-check:/probe:ro" \
  -e HOME=/check -e ROS_LOCALHOST_ONLY=1 -e ROS_LOG_DIR=/check/roslogs \
  -e PROBE_SRC=/source -e VI_PLANNER_BIN=/vip/lib/vi_planner/vi_planner \
  -e KINETIC=1 -e CARRY_POSE=1 -e PROBE_PATHS=1 \
  -e PROBE_SCAN_MAP=localization -e PROBE_STALL_TIMEOUT=60 \
  vi_ros2_dev:humble bash -lc \
  'source /opt/ros/humble/setup.bash &&
   source /ros2_rust_ws/install/local_setup.bash &&
   source /vip/local_setup.bash &&
   exec python3 -B /probe/route_probe.py tsudanuma 0 1 2'
```

`vi_ros2_dev:humble` と `/ros2_rust_ws/install` はVIのHumble開発イメージのものです。
ディスク退避を使う設定では、コンテナの書き込み領域に十分な空きが必要です。

## 試験の選び方

| 項目 | 指定 |
| --- | --- |
| サイト・対象点 | `tsudanuma` または `tsukuba2026` のあとに、順路内の0始まりの行番号を指定。省略すると全点。 |
| 連続到達 | `KINETIC=1 CARRY_POSE=1`。直前の到達姿勢を次に引き継ぎ、未到達で打ち切る。番号は連続範囲のみ。 |
| 単区間の計画と初回指令 | `KINETIC` と `CARRY_POSE` を外す。各点の手前の指定姿勢から開始し、計画と初回指令を得た時点で取り消す。 |
| 開始姿勢の指定 | `PROBE_INITIAL_POSE=x,y,yaw_rad`。単区間、または連続範囲の最初に適用。 |
| 地図座標で途中判定 | `KINETIC=1 PROBE_PROGRESS_Y=<地図のy座標>`。単区間のみ。判定後に取り消すため、到達試験ではない。 |
| スキャン源 | `PROBE_SCAN_MAP=navigation`（既定）または `localization`。`PROBE_NO_SCAN=1` はスキャンなしの対照。 |
| 試験だけの差し替え | `ROUTE_OVERRIDE` に試験用順路のコンテナ内パス、`DIAG_PARAMS` にVIパラメータのJSONオブジェクトを指定。 |
| 時間の上限 | `PROBE_TIMEOUT` は区間の時間上限（秒）。`PROBE_STALL_TIMEOUT` は停滞の判定時間（秒）。 |

`$OUT` に実効パラメータ・VIログ・模擬軌跡が出ます。`PROBE_PATHS=1` なら計画線も保存します。
`RESULT` の `target` は元の名前、`index` は読み込んだ順路内の行番号です。連続到達は
`status=4`、`missed=[]` で、時間切れ・停滞がない場合に限り成功です。
途中判定は `progress_y_s` が数値かどうかで区別します。
固定姿勢試験は `path_poses` と `cmd_s` を確認します。試験モードの判定を満たさなかった
区間があれば、コマンドは非ゼロで終了します。計画線と模擬軌跡の通過余裕は別に評価してください。
