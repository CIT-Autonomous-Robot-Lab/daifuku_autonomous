# 自律移動

保存済み地図を読み込み、自己位置推定、経路計画、経路追従を起動します。

場所別の `navigation.<場所>.launch.py` は、すべてPCD地図を使うEMCL3Dが既定です。
19FのPCDは同梱です。[津田沼](../../src/daifuku_maps/maps/tsudanuma/README.md)と
[つくば2026](../../src/daifuku_maps/maps/tsukuba2026/README.md)は別途配置し、
[つくば2025](../../src/daifuku_maps/maps/tsukuba2025/README.md)は座標を合わせたPCDを
`map_pcd:=`で指定します。

## tmuxで一式を起動する

Raspberry Pi本体にSSHでつなぎ、保存済み地図で自律移動を始める手順です。そのまま
貼り付けて実行できます。tmuxの基本操作は[日常操作と確認](operations.md#tmuxで作業する)を
参照してください。

まずコンテナを起動します。`raspicat`サービスが機体ドライバを立ち上げます。どの実装になるかは
`.env`の`COMPOSE_FILE`で決まり、標準は自前実装の`compose.original.yaml`です（Raspberry Pi 5では
必須。公式実装に替えるには`compose.rt.yaml`。
[Docker環境](../setup/docker.md#本体ドライバを選ぶ)）。

```bash
cd ~/daifuku_autonomous   # リポジトリを置いた場所
docker compose up -d
```

続いてtmuxセッションを作り、自律移動、モーター電源、状態確認用の3つの窓を開きます。

```bash
cd ~/daifuku_autonomous
tmux new-session -d -s nav -c "$PWD" -n nav
tmux send-keys -t nav:nav 'docker compose exec ros2 /ros_entrypoint.sh ros2 launch daifuku_bringup navigation.19f.launch.py use_sim_time:=false' Enter

tmux new-window -t nav -c "$PWD" -n motor
tmux send-keys -t nav:motor 'bash tools/control.sh motor on'

tmux new-window -t nav -c "$PWD" -n check
tmux send-keys -t nav:check 'bash tools/control.sh status' Enter

tmux attach -t nav
```

| 窓 | 中身 | 操作 |
|---|---|---|
| `nav` | 価値反復プランナ（経路計画・追従）、emcl3d（自己位置推定）、地図サーバ | 終了は`Ctrl-C` |
| `motor` | モーター電源 | `Enter` で入れる。終了時は `bash tools/control.sh motor off` で切る |
| `check` | ノードとトピックの確認 | |

`motor`の窓だけ`Enter`を送っていません。機体が動ける状態になる操作なので、周囲を
確認してから自分で実行してください。

`check`の窓では、起動後に次を確認します。

```bash
bash tools/control.sh ros topic hz /scan
bash tools/control.sh ros topic hz /odom
bash tools/control.sh ros node list
```

初期姿勢の設定とゴールの指定はRVizから行います。`docker/raspberrypi/`のイメージには
RVizが入っていないため、PC側の[GUI付き開発コンテナ](../setup/development-container.md)か
ネイティブ環境でRVizを開き、同じ`ROS_DOMAIN_ID`で接続してください。操作の順序は
[ゴールを指定する](#ゴールを指定する)にまとめています。

作業を終えるときは、モーター電源を切ってからセッションを閉じます。

```bash
bash tools/control.sh motor off
tmux kill-session -t nav
```

Mid-360のIMU融合（`use_mid360_imu`）は既定の`true`のまま使っています。`/odom`と
`odom -> base_footprint`を出すのはEKFで、`raspicat`サービスの本体ドライバは
`/wheel/odom`を出すだけです。**切り替えはリポジトリルートの`.env`の`USE_MID360_IMU`で**
行ってください（読むのは`raspicat`サービス1つだけです。変えたら
`docker compose up -d`）。**ドライバとEKFは同じlaunchが立てるので、片方だけ
切り替わる状態は作れません**
（[LiDARとオドメトリ](../setup/lidar.md#imuと車輪オドメトリ)）。

**起動時は機体を静止させておいてください。** Mid-360のジャイロの電源投入時バイアス
（実測+0.80 deg/s = 48 deg/min）を`prepare_mid360_imu`が測って引きます。

LiDAR ドライバを起動するのは `raspicat` サービス（`robot.launch.py`）です。
`lidar_z` と `publish_lidar_tf` は機体側で指定します。`lidar` は両方の launch にあり、同じ値にそろえます。
`lidar_z` の既定はこの機体で実測した 0.275 m です。機体を変えたら測り直してください。

津田沼で走らせるときは`navigation.tsudanuma.launch.py`を使います（[津田沼（EMCL3D）で動かす](#津田沼emcl3dで動かす)）。

## 基本起動

価値反復グローバル／ローカルプランナとMid-360が既定構成です。RVizは既定では
起動しません（実機がheadlessのため。PC側から開きます）。

場所別の launch では EMCL3D が既定です。`vi_planner` は `localizer: "external"` のまま、外部推定器の TF から姿勢を取得します。

**基本起動では、地図も場所ごとの調整も引数で渡しません。** 走らせる場所はlaunchの名前で
決まり（`navigation.19f.launch.py`なら`19f`）、`overrides`はその場所の
`src/daifuku_config/sites/<場所>/overrides.yaml`に固定です。使用する地図は、
そのファイルの`site:`節で指定します。

```yaml
site:
  map:
    navigation:   19f/map_19f.yaml   # 経路計画（/map）。daifuku_maps の maps/ からの相対パス
    localization: 19f/map_19f.yaml   # 自己位置推定（/map_loc）
```

`site:`はパッケージ名の段に並ばない予約節で、「その場所そのものに付く値」の置き場です
（いまは地図だけ）。**overridesの名前は場所であって、地図のファイル名ではありません**
（`19f` / `tsudanuma`。`maps/`のフォルダ名と同じ）。地図を差し替えるならこの行を直します。
場所を変えるときは別の場所のlaunchを立てます（**機体は立て直しません**）
（[日常操作](operations.md#走らせる場所を切り替える)）。

### 計画用地図と自己位置推定用地図

**経路計画と自己位置推定で別の地図を使えます**。
経路計画には入ってほしくない場所を手で塗り潰した地図を使い、自己位置推定には実測の
ままの地図を使う、という分け方が上流（[mugimaru_bringup](https://github.com/CIT-Autonomous-Robot-Lab/mugimaru_bringup)）の
運用です。1枚しか持てないと、塗り潰した壁をLiDARが見つけられずに自己位置が壊れるか、
経路が入ってほしくない場所へ引かれるかのどちらかになります。

| 役 | トピック | ノード | 読むもの | launch引数 |
|---|---|---|---|---|
| `navigation` | `/map` | `map_server` | `vi_planner` | `map:=` |
| `localization` | `/map_loc` | `map_server_loc` | `emcl2` | `map_loc:=` |

経路計画用の`/map`は`vi_planner`、自己位置推定用の`/map_loc`は`emcl2`が読みます。

場所別 launch の通常起動では `vq_map_server` が 2D 地図を `OccupancyGrid` として
配信します。地図は起動時に読み込むため、差し替えには launch の再起動が必要です。
VTC では `LoadMap` で地図を切り替えるため、従来の Nav2 map server を使います。
`autostart:=false` を指定した場合も、手動でライフサイクルを操作できるように
Nav2 map server を使います。

**同じ地図で走らせるときも2行とも書きます。** 片方を書き忘れたときは、もう一方の地図を
自動で使わず、起動時にエラーで止まります。同梱の
`19f`は2行とも同じ地図、`tsudanuma`は別の地図です。

**2枚を別にする構成は`localization:=emcl2`または`emcl3d`で使います。** `amcl`は従来の
起動契約を保ち、異なる2枚を指定するとエラーにします。`localization:=vi`（VIOLA）は
`vi_planner`の地図の購読が1つしかないので、経路計画と同じ地図を使います。

**`localization:=vi`（VIOLA）では`map_server_loc`を立てません。**
同じVIノードが`/map`を使って推定し、`map→odom`を所有します。
EMCL3D は PCD を元にした 3D 地図で推定し、`/map_loc` を読みません。自己位置推定用の
2D 地図が決まっていれば、RViz で実環境と見比べられるように `map_server_loc` が
`/map_loc` を配信します。

RVizには`Map (navigation)`と`Map (localization)`の2つの表示があり、**既定では後者
（`/map_loc`）がオンです**。経路計画用の地図には壁を描き足したり回廊の外を塗り潰したり
してあるので、実環境と見比べるには実測のままの自己位置推定用の地図が適しています。
自己位置がその場で回り出す症状を調べるときも、壁を貫通するスキャンは自己位置推定が
使っている地図と見比べてください（[困ったとき](troubleshooting.md)）。
経路が特定の場所を通らない理由を調べるときだけ`Map (navigation)`をオンにしてください。

**`localization:=amcl`も`/map_loc`を使います。** `daifuku_localization`が
自己位置推定用のmap serverとAMCLを起動します。VIでは`/map_loc`を出さないので、
RVizの表示は`Map (navigation)`へ切り替えます。

`map:=`を明示することもできますが、`site: map:`と別のファイルを指していると**起動時に
エラーで止まります**（別の場所の帯とEMCL2調整を載せたまま走るのを防ぐため）。承知の
うえで外部の地図を使う場合は、場所別入口ではなく
`navigation.vtc.launch.py overrides:=none map:=<外部地図> map_loc:=<外部地図>`を使います。
場所別入口に`overrides:=none`を渡して場所の固定を外すことはできません。
いずれも既定の地図へ落とさず、地図が決まらなければ起動エラーにします。

### 停止領域で B ボタンを待つ

停止領域のゲートは既定で起動します。同梱の `stop_zones_blank.pgm` は全白で停止領域が
ありません。ゲートは自己位置を待たずに自律速度をそのまま通すため、追加設定なしで走れます。
停止領域を使う場所では、`overrides.yaml` の既存の `site: → map:` に次のキーを追加します。

```yaml
site:
  map:
    stop_zones: 19f/stop_zones.pgm
```

相対パスは `daifuku_maps` の `maps/` が起点です。サイトに指定がないときは
試験用に `stop_zone_mask:=<PGMのパス>` も指定できます。

- 計画地図の PGM と同じ縦横・位置で、PGM（P5 または P2、最大値 255）を作ります。
  `0` と白（`255`）は背景、`1`〜`254` は停止番号です。境界はアンチエイリアスなしで塗ります。
  地図とマスクは対で扱い、変更後は navigation を再起動します。塗ったマスクを使うときは
  `LoadMap` で計画地図だけを切り替えないでください。
- 次に反応する最小の停止番号は `1` から始まります。機体中心がその番号以上の領域に入ると
  自律速度指令をゼロにし、最小値を「踏んだ番号 + 1」に進めます。例えば `1` で停止し、
  次に `3` で停止した後は、同じ番号の別領域も含めて `1`〜`3` を素通りし、`4` 以上で止まります。
- 静止をオドメトリで確認すると、ブザーが「ピッ、ピッ」と一度鳴ります。領域から出ても、
  停止状態は B を押すまで維持します。停止待ちでないときの B は先押しには使えません。
  navigation を立て直すと、最小の停止番号は `1` に戻ります。
- 走行中に `/odom`・自己位置 TF が古くなるか地図外に出ると、指令をゼロにします。
  位置が復旧した後も B が必要です。マスクを使うときは `velocity_smoother:=true` が必要です。

手動操作はこのゲートを通りません。ゲートは非常停止ではなく、実機は smoother の設定に
従って減速します。止めたい位置より手前から塗り、実測した停止距離と自己位置の誤差を
見込んでください。静止通知は `/odom` の速度に基づき、車輪の独立した静止確認ではありません。
確認時は `/cmd_vel_nav`・`/cmd_vel_gated`・`/cmd_vel_smooth`・`/odom`・`/stop_zone/stopped`
を記録すると、領域に入ってから実際に減速した位置を追えます。

### 起動コマンド

```bash
ros2 launch daifuku_bringup navigation.19f.launch.py \
  use_sim_time:=false
```

EMCL3D は Mid-360 の点群を使います。2D LiDAR だけで走る場合は、先に
[機体側の IMU 融合を無効にして 2D LiDAR を選び](../setup/docker.md#本体ドライバを選ぶ)、
navigation に `lidar:=2d localization:=emcl2` を指定してください。
つくば2025の専用スキャン構成はこの手順の対象外です。2D LiDAR の `/scan_raw` だけでは、
自己位置推定側が待つ `/scan_loc_raw` が配信されません。
RViz を同じ端末から開く場合は `use_rviz:=true` を渡します。

軽量Docker環境:

```bash
docker compose exec ros2 \
  /ros_entrypoint.sh ros2 launch daifuku_bringup navigation.19f.launch.py \
  use_sim_time:=false
```

## 自己位置推定を選ぶ

Nav2標準AMCLへ変更する場合:

```bash
ros2 launch daifuku_bringup navigation.19f.launch.py \
  localization:=amcl
```

指定可能な値は`emcl2`（別名`emcl`）と`emcl3d`と`amcl`と`vi`です。

### `localization:=emcl3d`（点群地図での6DoF推定）

外部パッケージ `emcl3d`（`NOPLAB/emcl3d`）を起動します。EMCL3D は `/scan` ではなく、
仰角フィルタを通した 2D 投影前の点群 `/livox/lidar_elevation` を 3D 地図と照合します。
EMCL3D は `map -> odom` の TF と `/mcl_pose` を出し、`vi_planner` は
`map -> odom -> base_footprint` の TF から姿勢を取得します。

既定では `vq_map_server_3d` が PCD を読み込んで圧縮地図を作り、EMCL3D はその地図を
展開せずに照会します。`emcl3d_map_source:=pcd` を指定すると、EMCL3D が従来どおり
PCD を直接読み込みます。

どちらの方式でも PCD が必要です。場所別の PCD は `overrides` の `site: map: pointcloud:`
で設定します（`19f` は `19f/map_19f.pcd`）。起動引数 `map_pcd:=` でも指定できます。
経路計画用の `/map` はどちらの方式でも 2D 地図です。
**PCDの座標が2D地図と揃っていないと、推定は合っていても経路がずれます**（19Fは未検証）。

```bash
ros2 launch daifuku_bringup navigation.19f.launch.py
```

`elevation_filter:=false`を指定すると、既定の購読先は生点群の`/livox/lidar`に戻ります。

### 外部姿勢の鮮度

`vi_tf_pose`は地図補正（`map -> odom`のTF）のタイムスタンプと、
そのタイムスタンプを初めて読み取った時刻のうち、早いほうを姿勢の時刻に使います。
EMCL3Dでは点群の時刻からの処理遅れも含みます。AMCLなどが未来の時刻を付けた場合は、
読み取った時刻から数えます。経過時間が上限に達すると`vi_planner`は追従を止めます。

上限の既定値はEMCL3Dでは1.0秒、その他の外部推定器では0.5秒です。場所ごとに変えるには、対象の`overrides.yaml`の
`daifuku_navigation.vi_planner.ros__parameters`に`external_pose_max_age_sec`を秒単位で指定します。
`0.0`を指定すると、姿勢が古くなってもこの条件では停止しません。
内蔵推定器（`localization:=vi`）ではこの上限を使いません。

### `localization:=vi`（プランナ内蔵の推定器）

`vi_planner`は2026-08-09の上流の更新から自己位置推定も持ちます（VIOLA）。これに
切り替えると**emcl2を立てず**、`map -> odom`も`vi_planner`が出します（`map_server`は
残ります）。

**使うかどうかはこの引数、どれを使うかは`localizer`**です。断片
（`src/daifuku_config/navigation/vi_planner.yaml`）の既定は`external`（＝外部の推定を読む）で、
そのまま`localization:=vi`を渡すと**起動時に止まります**。

**同梱の地図はいずれも`external`のままです。** 内蔵推定器を試すときだけ`localizer`を
下の値へ変更し、`localization:=vi`と組み合わせてください。

| 値 | 中身 |
| --- | --- |
| `adaptive` | 窓つきヒストグラムMCLの多重解像度版（belief窓は数MB）。観測が合わなくなると広域レベルへ広げて再定位するので、誘拐から戻れて未シードでも立ち上がる。**内蔵を使うならまずこれ** |
| `grid` | その1レベル版（要シード、再定位なし） |
| `belief` | 全地図にbeliefを持つ和積。未シードでも最初のスキャンからfree一様で立ち上がるが、窓がないぶん重い（VIと同じ格子＝`map_scale`後の全域に載る） |
| `viterbi` | 同じ場をmin-plusで回す変種。1観測183 msで追従の40 ms予算を超えるため実走行向きではない |

**「迷ったら分かる場所へ寄る」（`active_reloc`）は`localizer`だけでなく`solver`も選びます。**
判別点を出せるのは`adaptive` / `belief` / `viterbi`の3つ（2026-08-09の上流の更新で
`adaptive`だけではなくなった）ですが、アウトオブコアの解は単一ゴール専用なので、
`solver: "frontier2d_sparse_compact"`のまま`true`と書くと起動時に止まります。
19Fではemcl2への切り替えに伴い、`active_reloc`・`map_clear_from_scan`・`qmdp`の
上書きを外しました。`solver`は密（`frontier2d_sparse`）のまま維持しています。
`map_scale: 2`のとき、場1本のメモリ使用量は実測655 MBです。密ソルバを選んだ理由は
[`src/daifuku_config/README.md`](../../src/daifuku_config/README.md)にあります。

```bash
# 試す場所の設定で localizer を adaptive などへ変更した場合のみ
ros2 launch daifuku_bringup navigation.19f.launch.py \
  localization:=vi
```

初期姿勢はRVizの**2D Pose Estimate**（`/initialpose`）で与えます。内蔵推定器にとって
`pose_topic`は「自己位置の連続入力」ではなく**手動シード**で、メッセージが来るたび
beliefを張り直すためです（`adaptive`と`belief`は未シードでも立ち上がります）。推定姿勢は
`/mcl_pose`ではなく`/viola_pose`に出ます。

`localizer`を内蔵推定器に設定したまま`localization:=emcl2`を指定した場合も、起動時に
止まります。この組み合わせを許すと`map -> odom`の配信元が2つになり、さらに
`pose_topic`（`mcl_pose`）を20 Hzの手動シードとして読み込むため、**エラーも警告も
出ないまま自己位置の推定だけがおかしくなります**。

## 経路計画と追従

`vi_planner`をstandaloneで起動し、1本の価値関数で経路計画と追従を担います。
`navigate_to_pose`と`follow_waypoints`も同じノードが提供します。
BTやNav2のコントローラは立てず、NavFn・DWBへの切り替え引数もありません。

速度平滑化は`velocity_smoother`と`lifecycle_manager_navigation`が担い、平滑化した指令は`/cmd_vel_smooth`に出ます。
`velocity_smoother:=false`なら停止領域ゲートも外し、VI が `/cmd_vel_smooth` へ直接出します。
停止マスクを明示しているときは、この設定との組み合わせを起動時にエラーにします。
地図サーバ、AMCL、ライフサイクル管理などの共有ユーティリティは引き続き使います。

```bash
ros2 launch daifuku_bringup navigation.19f.launch.py
ros2 launch daifuku_bringup navigation.19f.launch.py velocity_smoother:=false
```

ゴールを送り直す前に、機体は3秒止まります。その間にスキャンを取り込んで場を更新します。
上限は`src/daifuku_config/navigation/vi_planner.yaml`の`goal_retry_limit`です。
巡回の失敗時動作は同じファイルの`stop_on_failure`で設定します。

`vi_planner`は既定でアウトオブコアソルバ（`frontier2d_sparse_compact`）で解きます。
状態配列を確保せず、確定した価値関数と方策だけを12バイト/状態で持つので、地図が
大きくなっても載ります。経路計画と経路追従はその確定出力を共有場として使い、追従が
スキャンから書いたペナルティを全域伝播（`global_sweep`、既定で有効）が広域の経路まで
広げます。狭域・広域は独立したworkerで常時反復し、収束後も再確認します。
共通の CPU 配分は 1 コア基準で `local_cpu_share: 1.5`、`global_cpu_share: 0.2` です。
局所は有限の正値で1を超えると補助スレッドを使えます。広域は`0 < share <= 1`です。
実際のスレッドCPU時間で休止量を決め、制御周期やロック待ちは計算時間と区別します。
初回solve・先読み・自己位置推定・制御のCPU使用量はこの配分に含みません。

`19f`では`map_scale: 2`でプランナ内部だけを0.10 m/セルに粗くしています（地図、
自己位置推定は0.05 mのままです）。**この地図は2026-08-09に密ソルバ
（`frontier2d_sparse`）へ戻したので、`map_scale: 2`はいまは必須です**——`active_reloc`が
アウトオブコアを受け付けないためで、密は状態1つあたり80バイト要り、scale 1では2.53 GBに
なります（scale 2の実測655 MB。マシンの`MemAvailable`を
超える地図では、確保してからOOMされる代わりに起動を止めます。上限のキー`dense_limit_mb`は
2026-08-09の上流の整理で消え、`/proc/meminfo`の値そのものが基準になりました）。値の導出は
[`src/daifuku_config/README.md`](../../src/daifuku_config/README.md)にあります。

## 津田沼（EMCL3D）で動かす

`navigation.tsudanuma.launch.py`は自己位置推定の既定が`emcl3d`です。地図は3つ使います。

| 役 | ファイル（`daifuku_maps`の`maps/tsudanuma/`から） |
|---|---|
| 経路計画（`/map`） | `navigation/tsudanuma-challenge_nav_corridor.yaml` |
| 2D自己位置推定（`/map_loc`） | `localization/tsudanuma-challenge_loc.yaml`（`tsudanuma-challenge_loc3.pgm`） |
| EMCL3D | `map_tsudanuma_aligned.pcd` |

PCDはGitに含めません。取得と座標の整合（`tools/maps/align_tsudanuma_pcd.py`）は
[地図の説明](../../src/daifuku_maps/maps/tsudanuma/README.md)の手順で行います。
変換後のPCDが無いと起動前の地図検査で止まります。

```bash
ros2 launch daifuku_bringup navigation.tsudanuma.launch.py
```

起動後は RViz の「2D Pose Estimate」で初期位置と向きを与えます。実機では
`use_sim_time:=false` を使い、[実機と PC の時計](troubleshooting.md#raspberry-pi-と-pc-の時刻がずれる)を合わせておきます。

計画地図は順路から生成した回廊です。順路を変えたら
`navigation/tsudanuma-challenge_nav.yaml`（`tsudanuma-challenge_nav3_9.pgm`）を元に
`tools/maps/corridor_map.py`で再生成し、`tools/maps/verify_{map_thresholds,corridor_orientation,waypoints}.py`で
自由セル・連結性・上下方向を検算します（PGMの行0は地図のy最大側）。
順路の半径下限と既知事項は[`src/daifuku_config/README.md`](../../src/daifuku_config/README.md)にあります。

津田沼では計画地図を読み込んだあと、`map_scale: 3`でVIの内部解像度を0.30 mにします。
配信する`/map`の解像度は変わりません。ソルバとメモリ使用量の目安は
[地図ごとの解像度とメモリ](../../src/daifuku_config/README.md#地図ごとの解像度とメモリ)を参照してください。
津田沼で先読みを使う構成は8 GB機が前提です。4 GB機で走らせる場合は
[先読みを無効にしてください](#次の点を走行中に解いておくwaypoint_prefetch)。

`navigation.tsudanuma_exp.launch.py` は津田沼のセンサー・自己位置推定設定を使い、
VI には[蛇行コスト地図](../../src/daifuku_maps/maps/tsudanuma_exp/README.md)を渡す実験用の入口です。

## ゴールを指定する

RVizで次の順に操作します。

1. 「2D Pose Estimate」で地図上の初期姿勢を設定
2. センサーデータと地図が重なることを確認
3. 「Nav2 Goal」で移動先を指定

自律移動中は緊急停止をすぐ操作できる状態を保ってください。

**「2D Goal Pose」ではゴールを出せません。** waypoint を足すための`/waypoint/pose`へ
付け替えてあります（次節）。押しても機体は動かず、エラーも出ません。単発のゴールは
上の「Nav2 Goal」を使ってください。

## Waypointを並べて巡回する

`WaypointManagerPanel`（`daifuku_waypoint_manager`）で、複数の通過点を並べて巡回できます。
パネルは順路を機体側の`waypoint_runner`へ渡し、`waypoint_runner`が`/follow_waypoints`へ送ります。RVizの左に出ていない場合は
**Panels → Add New Panel**から追加します。

1. 「2D Goal Pose」で地図上をクリック＋ドラッグ。クリック位置が座標、ドラッグ方向が
   向きになり、パネルの一覧に1点ずつ増える
2. 「Move Up」「Move Down」で順番を、「Delete Selected」などで不要な点を整理
3. 「Start」で巡回開始、「Cancel」で停止

**「Cancel」はいつでも押せて、`/follow_waypoints`と`/navigate_to_pose`の
ゴールを全部止めます。** RVizを起動し直したあとのゴールや「Nav2 Goal」で送った単発の
ゴールなど、パネルが管理していないゴールも止まります。詳細は
[`src/daifuku_waypoint_manager/README.md`](../../src/daifuku_waypoint_manager/README.md)。

同梱の順路はパネルの「Load YAML」で読み込みます。
19Fでは[短縮順路（3点、最初の点で一時停止）](../../src/daifuku_maps/waypoints/waypoints_19f_short_v1.0.yaml)も選べます。
津田沼用は[津田沼の地図と順路](../../src/daifuku_maps/maps/tsudanuma/README.md#2d地図と順路)を参照してください。
津田沼の順路は19Fでは点が地図の外に出るため使えません。

RVizのFixed Frameとwaypointの`frame_id`が一致している必要があります。ずれていると
追加も追加読み込みも拒否され、パネルのステータス行にだけ理由が出ます。

点と点のあいだに人工的な待ち時間は入れず、到達後は次の点へ進みます。
到達範囲は`goal_margin_radius`と`goal_margin_theta`で指定します。
失敗時の動作は`src/daifuku_config/navigation/vi_planner.yaml`の
`stop_on_failure`で設定します。
`stop_on_failure: false`なら行けない点があっても巡回を続け、完了時に取りこぼした点数が
ステータス行に出ます。

### 次の点を走行中に解いておく（`waypoint_prefetch`）

次のゴールに一致するキャッシュや先読み結果がなければ、価値関数のsolve中は停止します。
solveの過去の実測は19Fが29秒、津田沼が87秒です。
キャッシュと先読みの照合は`(x, y, 整数度の向き)`の完全一致で、同じセル内でも
座標が異なれば再利用しません。向きは0以上360未満へ正規化し、整数度へ切り捨てます。

`src/daifuku_config/navigation/vi_planner.yaml`の`waypoint_prefetch`を`true`にすると、いまの点へ
走っているあいだに次の点を別スレッドで解いておき、着いたらsolveを飛ばして受け取ります。

共通設定は `false` です。津田沼（実験サイトを含む）とつくば2025・2026では、場所別設定で `true` にしています。
19Fでは無効です。

`/follow_waypoints`の次のゴールが先読みの対象です。ログの
`prefetched the value function`は先読みの計算が終わったことを示します。
追従にその結果を使ったかどうかは、`adopted from prefetch`が出たかで確認します。

先読みを有効にすると、現在のゴールと次のゴールの価値関数を同時に保持します。
`compact_sink_dir`を指定していない場合、compactソルバは`compact_ram_limit_mb`を使って
価値関数と方策の出力1本をRAMに置くか判断します。出力が閾値を超えるとディスクに置きます。
この設定は先読みを含むプロセス全体のメモリ使用量を制限しません。
先読みの計算でCPU負荷が増え、制御周期がずれることもあります。
4 GB機で走らせる場合は、対象の`src/daifuku_config/sites/<場所>/overrides.yaml`で
`waypoint_prefetch`を`false`にしてください。走行中に停止するようになった場合も、
先読みを無効にして切り分けます。

詳細は[`src/daifuku_waypoint_manager/README.md`](../../src/daifuku_waypoint_manager/README.md)。

### 経路が引けた時点で走り出す（`early_start`）

先読みは計算を始める時刻を早めますが、`early_start`は計算量を減らします。
価値関数は地図全域について解きますが、走り出すのに必要なのは**いまの姿勢から
ゴールまでの経路**だけなので、経路が引けた時点でsolveを打ち切れます。

共通設定では `early_start` は `false` です。19Fと津田沼（実験サイトを含む）では `true` にしています。
つくば2026では無効のため、初回は全域の計算を終えてから追従を始めます。打ち切りの判定は
ロールアウトそのもの（`compute_path_to_pose`が返すのと同じ辿り方）なので、
**打ち切った場でも経路は必ず引けます**。先読みとは別物なので、両方同時に有効に
できます。

```
vi_planner: value function solved in 11.40s (iters=93), cut short at the first path to the goal [follow_path]
vi_planner: path with 388 poses in 0.31s (solved_now=true, iters=93, truncated)
```

代償は**経路の外が未確定のまま残る**ことです。機体が経路から外れて方策が引けなく
なると、打ち切った場を捨てて最後まで解き直します。このとき**機体は走行中に止まった
まま**フルのsolveを待つので（津田沼なら87秒）、打ち切らなかった場合より待ちは長く
なります。

```
vi_planner: dropped the truncated value function (early_start) after 30 ticks without an action; the next request solves it to convergence
```

外れなければ解き直しは要りません。`global_sweep: true`（既定）なら、打ち切った残りは
**走りながら**埋まっていきます（早期走り出しで未確定の場を渡されたときだけは起点が要るので、
密は地図を丸ごと種に積み、compactは丸ごと修復の待ち行列へ入れます）。

compactソルバでは地図によって計算を短縮できない場合があります。
値は値バンド単位でしか確定せず、
バンド幅は`4 × 1手で進む最大セル数 × 最大ペナルティ`です
（`frontier2d_sparse_compact.rs`の`couple_margin`）。`19f`の
0.1 m/セル・`action_forward_m` 0.5 m・`map_penalty: 30`なら
4×5×30＝600ステップ、1ステップ0.5 mなので**300 m相当**になります。**これは式に
値を入れただけで、実測ではありません**（バンド幅の実測は取っていません）。
地図の値域が丸ごと1バンドに収まると波2つで解き終わってしまい、打ち切る隙がありません。
このとき**エラーも警告も出ず、ただ何も短くなりません**。建物1フロア程度の広さは
こちら側の見込みで、効くのはそれより広い地図です。19Fは密へ戻したので
バンドが無くなり、効くようになりました（上の600ステップの話は
compactだった頃のものです）。前進量とペナルティを下げても
`map_scale`を上げてもバンドは狭くなり、効きやすくなります。効いたかは上のログの`cut short` /
`truncated`で判断してください。

密ソルバ（`solver: "frontier2d_sparse"`に戻したとき）にはバンドが無いので、地図の
広さに依らず効きます。

**まだ実機でもpi4_simでも通していません。**

## 価値反復の表示

キャッシュのないゴールでは、地図サイズにより計算に数秒から数十秒かかる場合があります。
座標と整数度の向きが完全に一致するゴールへの再計画は、価値関数キャッシュを再利用します。

`rviz/navigation.rviz`には次のOccupancyGrid表示があります。

- `/value_function`: 価値関数のθ=0スライス。計算途中も既定500 ms間隔で更新
- `/local_window_value`: 機体周りの追従ウィンドウ（既定はカプセル、前後2.5 m・横2.0 m）の値。スキャン由来のペナルティと局所反復をリアルタイムに表示
  **2026-08-20から窓の形がそのまま見えます**——`local_shape`で
  矩形以外にすると、形の外は未知（-1）で出るためです
- `/belief`: VIOLAの自己位置belief（`localization:=vi`かつ`localizer`が`external`以外のときのみ）。**既定では表示オフ**——未収束のbeliefは自由空間ほぼ全域が非ゼロで、最前面に0.9の濃さで塗ると地図も価値関数も隠れるため。見るときはDisplaysでチェックを入れる

価値関数は1本しかないため、以前あった`/local_value_function`はありません。

表示にはRVizのMapを使い、Color Schemeを`costmap`にします。
