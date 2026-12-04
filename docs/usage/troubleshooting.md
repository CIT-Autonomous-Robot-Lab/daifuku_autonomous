# トラブルシューティング

- [通信と時刻同期](#通信と時刻同期)
- [機体・センサー・自己位置](#機体センサー自己位置)
- [自律移動と巡回](#自律移動と巡回)
- [起動・表示・ログ](#起動表示ログ)

## 通信と時刻同期

### 機体のトピックが見つからない

1. 機体とPC／コンテナの`ROS_DOMAIN_ID`を一致させる
2. 両側の`ROS_LOCALHOST_ONLY`が`0`であることを確認する
3. PCから機体のIPへ到達できるか確認する
4. Docker Desktopのhost networkingを有効にする
5. Windows／LinuxファイアウォールでDDS通信を許可する
6. 機体側ドライバが起動しているか確認する
7. VPNや不要なNICを一時的に切り分ける

`docker/raspberrypi/compose.common.yaml`と`docker/dev/compose.yaml`の`ROS_DOMAIN_ID`既定値は`90`です。
設定を変更した直後は、以前の環境を使う ROS 2 daemon を避けて `ros2 topic list --no-daemon` で確認します。

Pi本体のネイティブノードと同じPi上のコンテナとの間でトピックが見えない場合は、
下記のディスカバリとSHMの項目も確認してください。

WSL2から見ている場合、**3のpingが通ってもDDSが通るとは限りません**。既定のNATでは
pingとsshだけがSNATで通り、DDSは参加者が広告するロケータ（`172.31.x.x`）へ機体側から
返せないため見えません。`wslinfo --networking-mode`を確認し、
[ROS 2ネットワーク](../setup/network.md#wsl2から直接つなぐ)のbridged設定を使ってください。
`None`と表示される場合はmirroredの適用に失敗していて、WSLにNICがありません。

### ノードが現れたり消えたりする（ディスカバリが不安定）

Pi本体でネイティブノードと`docker/raspberrypi/`コンテナを同時に動かす構成で、負荷が上がると
発生します。原因は、各DDS参加者が相手から到達できないwlan0側のロケータまで広告し、
そのぶんUDPバッファが逼迫することです。

`docker/raspberrypi/fastdds_udp_whitelist.xml`をホストとコンテナの両方で使ってください。
コンテナ側は`compose.common.yaml`が設定済みなので、必要な作業はPi本体側だけです。

```bash
# Pi本体の ~/.bashrc へ追記
export FASTRTPS_DEFAULT_PROFILES_FILE=/path/to/daifuku_autonomous/docker/raspberrypi/fastdds_udp_whitelist.xml
echo "$FASTRTPS_DEFAULT_PROFILES_FILE"
```

whitelist内の`192.168.1.50`はPiの固定IPです。ロボットLANのアドレスが異なる場合は
XMLを書き換えてください。詳細は[ROS 2ネットワーク](../setup/network.md#raspberry-pi本体でのdds設定)を参照してください。

### `ros2`コマンドを何度か中断したあと、そのノードだけ届かなくなる

`ros2 topic echo`や`ros2 service call`を`timeout`や`Ctrl-C`で落とすことを繰り返すと、
**グラフ上は正常なまま、データだけが流れなくなる**ことがあります。`ros2 node info`も
`ros2 topic info`も購読者数まで正しく答えるのに、`ros2 topic pub`が出した指令はノードに
届かず、`ros2 topic echo`は何も受け取りません。原因を見誤りやすいので先に疑ってください
（2026-08-04、Pi 5のraspicat_driverで遭遇。ノード側にログを仕込んでコールバックが
呼ばれていないことまで確認した）。

**そのノードのコンテナを再起動すれば直ります。** 原因は特定していません（片方向だけが
落ちること、グラフは無傷であること、再起動で戻ることまでが実測）。調べるときは
`--once`や`-t <回数>`を付けて、CLIを殺さず自分で終わらせるようにしてください。

### TFが20秒以上遅れてゴールが中断する

Pi 4で参加者が20個近くになり、すべてUDPで通信していると、購読者ごとの`sendmsg`で
カーネルが飽和します（実測でsys 57%、load 24）。TFのタイムスタンプが大きく遅れ、
Nav2のゴールが次々と中断します。

同一ホスト内の通信を共有メモリ（SHM）へ切り替えて解消します。上記のプロファイル
設定に加えて、次の2点を確認してください。

- `docker/raspberrypi/compose.common.yaml`に`ipc: host`があること（`/dev/shm`をホストと共有する）
- `docker/raspberrypi/compose.common.yaml` の `user` がホストの ROS プロセスの UID と一致していること

Fast DDSはSHMセグメントを0644で作成するため、root権限のコンテナと非rootのホストが
混在すると互いのポートを開けません。Fast DDS 2.6にはUDPへのフォールバックがないため、
トピックがエラーも出ないまま止まります。

```bash
# ホスト側のROSプロセスのuidを確認する
id -u
ls -l /dev/shm | head
```

### Raspberry Pi と PC の時刻がずれる

PC から実機のトピックは見えるのに、RViz で TF が「古すぎる」「未来の時刻」と出る場合は、
実機と PC のシステム時計を比較します。Pi 上でも Mid-360 のデータだけがずれる場合は、
[Pi と Mid-360 の gPTP](#mid-360のスキャンが古すぎると拒否される)を確認してください。

1. Pi と PC のホスト上で、ほぼ同時に `date -u '+%Y-%m-%d %H:%M:%S.%N UTC'` を実行します。
   Windows では PowerShell で `(Get-Date).ToUniversalTime().ToString('o')` を使います。
   WSL や VM 内で RViz を使う場合は、その Linux 環境の時刻も比較してください。
2. 時計を直す前にゴールを取り消し、モーター電源を切ります。記録中なら rosbag を終了します。
   地図作成中なら地図を保存します。そのあと navigation または mapping を止めます。
   Pi の時計を変更する場合は、Pi のリポジトリルートで `docker compose stop raspicat` も実行します。
3. Pi と PC の両方を、到達可能な NTP 時刻源に同期します。時刻源には同じサーバーを使えます。
   ロボット用 LAN だけでは外部の NTP に届かない構成では、Wi-Fi などを使うか、その LAN 内で利用できる NTP サーバーに接続してください。
   RViz PC を時刻源にする場合は [Pi 5 のセットアップ](../setup/raspberry-pi-5.md#インターネットがない現場で-rviz-pc-と時刻を合わせる)を参照してください。
   有線で Pi に SSH できるだけでは、外部の NTP に届くとは限りません。

標準セットアップの Pi では `chrony` が動きます。コンテナの外で次を実行します。

```bash
chronyc sources -v    # 選ばれた時刻源に ^* が付く（NTP サーバーの場合）
chronyc tracking      # Leap status が Normal か、System time の補正残量が小さいか確認
```

`^*` がなければ、時刻源への接続と `systemctl status chrony` を確認します。
時刻源を選んだあとも大きな補正が残り、待てない場合に限り、機体と ROS ノードを停止した状態で
`sudo chronyc makestep` を実行します。このコマンドは時計を一度に進めたり戻したりします。

PC は使っている時刻同期サービスで確認します。

- Linux の chrony: Pi と同じ確認コマンドを使います。
- Linux の systemd-timesyncd: `sudo timedatectl set-ntp true` で自動同期を有効にし、
  `timedatectl status` で `System clock synchronized: yes` を確認します。
- Windows: 設定の「日付と時刻」で時刻の自動設定を有効にして「今すぐ同期」を実行します。
  接続先や状態は `w32tm /query /status` で確認できます。
  Windows 側だけ直って WSL 側の時刻がずれたままなら、作業中の WSL プロセスを終了してから `wsl --shutdown` を実行し、WSL を開き直します。

同期後に両側の UTC をもう一度比較します。`raspicat` を止めた場合は、
機体を静止させたまま `docker compose start raspicat` で起動します。
Pi 5 で Mid-360 を使う場合は gPTP と点群の時刻も確認します。
実機では `use_sim_time:=false` のまま launch と RViz を起動し直し、TF とスキャンが表示されることを確かめてから走行を再開します。

### Mid-360のスキャンが「古すぎる」と拒否される

`message filter dropping message` などが **Pi 上でも** 出るときは、Mid-360 と Pi の時刻を比べます。
一度 PTP で同期した Mid-360 は、マスターが止まっても自分の時計で動き続けます。
Pi 5 のホストで gPTP マスターが動いているか確認してください
（[時刻同期](../setup/lidar.md#時刻同期)）。

```bash
systemctl is-active livox-phc2sys livox-ptp4l
journalctl -u livox-phc2sys -u livox-ptp4l -n 30
```

時刻がずれている場合は Pi の時刻同期と有線接続を確認します。gPTP サービスが導入済みで
停止していた場合は、モーター電源を切った状態で `sudo systemctl restart livox-phc2sys livox-ptp4l`
を実行します。Pi 側の ROS 環境で `/livox/lidar` の `header.stamp` を調べ、Pi の現在時刻との差が
増え続けたり、点群が未来の時刻になったりしないことを確認してください。

## 機体・センサー・自己位置

### 遠隔操作しても機体が動かない

`twist_mux`（`robot.launch.py`の`twist_mux:=true`が既定）を挟むと、ドライバが
購読するのは`/cmd_vel_mux`です。人が出す指令の宛先は
`/cmd_vel_teleop`（優先度100）で、`/cmd_vel_smooth`は自律側の出力（優先度10）です。

```bash
ros2 node list | grep twist_mux
ros2 topic hz /cmd_vel_mux          # 指令を出しているあいだだけ流れる
ros2 topic hz /cmd_vel_teleop        # 手動入力が届いているか
```

手動側の優先度が高いため、自律側が配信中でも手動指令は通ります。
手動入力が届いているのに`/cmd_vel_mux`が配信されない場合は、`twist_mux`の起動状態と設定を確認します。
パネルはゴール実行中にteleopを無効化するので、「中断」で手動へ戻してください。
パッドはSTART長押しでteleopへ入りますが、ゴールは取り消さず、切ると自律走行が再開します。
最後の手動指令から`timeout`（0.5秒）が過ぎると自律側へ譲るため、
`control.sh stop`で一度ゼロを送っても、自律走行が再開する場合があります。

`control.sh`の`CMD_VEL_TOPIC`は`/cmd_vel_teleop`が既定なので、`twist_mux:=false`で
起動しているときだけ`CMD_VEL_TOPIC=/cmd_vel_smooth`を渡してください。逆に`twist_mux`
ノードが立っていない（イメージを焼き直していない）場合は、`ros2 launch`が
`package 'twist_mux' not found`で止まります。

確実に止めるのはモーター電源（`control.sh motor off`）です。優先度は非常停止では
ありません。

### `/scan`が配信されない

`raspicat` サービスが LiDAR の生データを出し、navigation または mapping が `/scan` を生成します。

1. `docker compose logs raspicat` で LiDAR ドライバの起動を確認する。
2. 2D LiDAR は `/scan_raw`、Mid-360 は `/livox/lidar` が届くか確認する。
3. 機体側と navigation または mapping の `lidar:=` が一致しているか確認する。
4. Mid-360 では `/livox/lidar_elevation`（仰角フィルタが有効な場合）、`/scan_raw`、`/scan` の順に確認する。
5. `/scan_raw` まで届くなら、navigation または mapping に `scan_filter_enabled:=false` を指定し、角度フィルタの影響を調べる。

### Mid-360で`bind failed`になる

`src/daifuku_config/robot/sensors/MID360_config.json` の `host_net_info` に指定した IP が、
ドライバを動かすホストの有線 NIC に割り当てられているか確認します。LiDAR 本体も同じセグメントに合わせます。

### TFが競合または不安定になる

**静止しているのに姿勢が細かく震える／追従を始めた瞬間に機体が回り出す**なら、
`odom -> base_footprint`と`/odom`を2つのノードが出しています。EKFと車輪ノードが同時に
配信すると、tf2は届いた順に上書きするので姿勢が2つの答えのあいだで振動します。
**エラーも警告も出ません**（2026-08-05の実機の症状がこれでした）。

```bash
ros2 topic info /odom          # Publisher count: 1 が正。2 なら二重配信
ros2 topic hz /wheel/odom      # use_mid360_imu:=true のときだけ出る
ros2 run tf2_ros tf2_echo odom base_footprint
```

`use_mid360_imu` を読むのは `robot.launch.py` だけです。同じ launch がドライバと EKF を
切り替えるため、navigation や mapping との引数の食い違いでは二重配信になりません。
配信元が 2 つある場合は、`docker exec` などから起動した `robot_bringup` が残っていないか確認します。

```bash
docker compose exec raspicat ps -ef | grep ekf_node
```

> 2026-08-07より前はEKFが`navigation`側にあり、`robot_bringup`と`navigation`の片方にだけ
> `use_mid360_imu:=`を書くとこの状態になりました。EKFを機体側へ移したのでその穴は
> ありません。

切り替えは`.env`の`USE_MID360_IMU`で行ってください（変更後は`docker compose up -d`。
環境変数は起動時にしか読まれません）。配線の詳細は
[LiDARとオドメトリ](../setup/lidar.md#imuと車輪オドメトリ)。

`odom -> base_footprint` が出ないときは `docker compose logs raspicat` で機体側を確認します。
この TF を配信するのは、IMU 融合を使う場合は EKF、使わない場合は本体ドライバです。

センサーTFもURDFと`publish_lidar_tf:=true`の両方から配信しないでください。

**ヨーだけがゆっくり回り続ける**場合はジャイロのバイアスです。起動時に機体が動いて
いるとバイアスを測れず、`prepare_mid360_imu`が`still moving, so the gyro bias is not
measured yet`を出したまま補正なしで通します。この個体の実測は+0.800 deg/s
（=48 deg/min）で、放置すると走行に効く大きさです。静止させて立て直すか、値を
`gyro_bias`に固定してください。

### EMCL2が`failed to compute odom pose`／`can't get odometry info`と出る

`odom -> base_footprint`の配信元がない状態です。EMCL2は`map -> odom`を出す前に
この区間のTFを参照するため、配信されていなければ推定できません。
まず配信元が動作しているか確認します。

```bash
ros2 topic hz /odom
ros2 run tf2_ros tf2_echo odom base_footprint
```

`Invalid frame ID "odom"`が返るなら本体ドライバが停止しています。ノードは
`activated`まで到達してから停止し、ログには何も出ないので、プロセスの状態を直接確認してください。

```bash
ps -eo pid,stat,comm | grep raspimouse    # Zl+ = ゾンビ
sudo dmesg -T | tail -40
```

**`use_light_sensors: true`でrtmouseがカーネルoopsを起こします**（2026-08-03、
Pi 4 Model B Rev 1.5 / 5.15.0-1098-raspi で確認）。`raspimouse`が`/dev/rtlightsensor0`を
`light_sensors_hz`（100 Hz）で読み、rtmouse側の`mcp3204_get_value`でページフォルトして
プロセスごと落ちます。

```
Unable to handle kernel paging request at virtual address ...
pc : osq_lock+0x7c/0x1a0
  mcp3204_get_value+0x98/0x120 [rtmouse]
  sensor_read+0x98/0x2f4 [rtmouse]
note: raspimouse[...] exited with preempt_count 1
```

`src/daifuku_config/robot/robot/raspicat.yaml`の`use_light_sensors`は`false`にしてあります。
`/light_sensors`を使うものはこのワークスペースにありません。

背景として、mainlineの`mcp320x`（IIO）が同じSPIチップセレクトを掴んでいます。

```bash
ls -l /sys/bus/spi/drivers/mcp320x/    # spi0.0 -> ... があれば競合
```

rtmouseもMCP3204に直接アクセスするため、両方のドライバが同じデバイスを使おうとして競合します。光センサを
使いたい場合は`mcp320x`をブラックリストに入れてから試してください。

**oopsが出た後はリブートしてください。** ロックを握ったままプロセスが死ぬので
（`preempt_count`が漏れ、`lsmod`の参照数が戻らない）、`rmmod`も効きません。

### EMCL2の推定姿勢がその場で回転する

RESETのログが毎スキャン出て、推定姿勢が回り続ける場合です。非貫通率（alpha）が
`alpha_threshold`を下回り続け、膨張リセットとセンサーリセットが常時発動しています。

根本原因は地図と実環境の不整合です。実測では有効ビームの28%が地図上の壁を貫通して
おり、alphaが0.0〜0.4に張り付いていました。

1. RVizでスキャンと地図の壁が重なるか確認する。**表示は`Map (localization)`のほう**
   （既定でオン。`Map (navigation)`は`/map`＝経路計画用の地図で、そちらは手で壁を
   描き足したり回廊の外を塗り潰したりしてある。[地図の使い分け](navigation.md#計画用地図と自己位置推定用地図)）
2. ずれている場合は[地図作成](mapping.md)からやり直す
3. 地図を取り直すまでの暫定処置として、`alpha_threshold`を下げ、
   `expansion_radius_orientation`を狭め、`sensor_reset: false`にしてリセットを抑制する。
   この3つは地図固有の値なので、断片の`src/daifuku_config/localization/emcl2.yaml`ではなく
   対象の `src/daifuku_config/sites/<場所>/overrides.yaml` に置く

現在の設定値と背景は[設定リファレンス](configuration.md#自己位置推定の暫定設定)を
参照してください。地図を取り直したあとは既定寄りの値へ戻してください。

## 自律移動と巡回

### Waypointパネルが`Robot: Error: follow_waypoints action server is unavailable`と出す

機体側の`waypoint_runner`がゴールを送る前に止まっているので、サーバ側が居ません。
ステータス行が`Start requested`のまま変わらないときは、`waypoint_runner`自体が居ません
（navigationが立っていないか、古いビルドです）。
`/follow_waypoints` を提供するのは、navigation の公開 launch が起動する `vi_planner` です。
`robot.launch.py`だけでは出ません。

**`ros2 action list`だけではサーバの有無を判別できません。** クライアントしかない
アクションも表示されるため、RVizやパネルを開いているだけで`/follow_waypoints`が
一覧に現れます。`info`で
`Action servers:`の数を見てください（`ros2 daemon`のキャッシュが古いと同じノードが
2つに見えることがあるので、数が合わないときは`ros2 daemon stop`のあと10秒ほど待つ）。

```bash
ros2 action info /follow_waypoints   # Action servers: 1 (/vi_planner) が正
```

navigation が起動しているのにサーバーが 0 なら、`vi_planner` の起動ログで `actions=` の行を確認します。
旧バイナリは `standalone` を無視し、`compute_path_to_pose` と `follow_path` だけを提供する場合があります。

```
vi_planner: ready (solver=..., actions=compute_path_to_pose + follow_path
            + navigate_to_pose + follow_waypoints (standalone: no Nav2 nodes), 10Hz)
```

このログに `navigate_to_pose` と `follow_waypoints` がなければ、
[固定版にそろえる手順](../setup/docker.md#固定版にそろえる)に従って、実機の `src/value_iteration3` を
`daifuku_autonomous.repos` の固定コミットと照合し、再ビルドしてください。

### 古いWaypointパネルから巡回できない

現在は機体側の`waypoint_runner`が`/follow_waypoints`へ送ります。古いプラグインが
`/navigate_through_poses`へ送っている場合、そのサーバは存在しません。
RVizを起動している開発コンテナで`daifuku_waypoint_manager`を建て直してください。

```bash
ros2 action info /follow_waypoints
ros2 node info /vi_planner
```

ゴールを受けてから中断する場合は、TFの遅延と地図・ゴール座標の不一致を確認します。

### 価値反復の最初の経路計算が遅い

新しいゴールでは地図全体の価値関数を解くため、数秒から数十秒かかる場合があります。ログで計算時間を確認してください。同じゴールへの再計画はキャッシュされます。

### 通路を塞いでも`/value_function`が変わらない

`vi_planner` は追従窓で変わった値を地図全体へ伝播します。表示が変わらないときは、RViz の表示と通路の塞がり方を確認します。

RViz では `/local_window_value` が機体と一緒に動きます。窓が移動すると下にある
`/value_function` が見えるため、値が元に戻ったように見えることがあります。
全域の値を定期的に表示するには `global_sweep: true` と正の `value_publish_interval_ms` が必要です。
`ros2 param get /vi_planner global_sweep` と `ros2 param get /vi_planner value_publish_interval_ms` で実行中の値を確認します。
`value_publish_interval_ms: 0` では伝播が完了したときだけ配信します。壁沿いの走行中など、
伝播が続いている間はエラーが出ず、全域表示も更新されません。

スキャンは検出点にコストを加えます。通路の脇を抜けられる場合、遠方の値はほとんど上がりません。
ホスト上の実測では、一部だけを塞いだときは +0.75 ステップ（`cost_drawing_threshold: 60` で色 1 段）、
幅いっぱいを塞いだときは 13→38 ステップでした。

伝播が動いているかはログで見ます。走行中は壁が窓に入るたびに次の伝播が積まれるので、**上の行はまず出ません**。

```
vi_planner: global propagation settled in 3.4s (358 tiles)                  # 待ち行列が空になった
vi_planner: global propagation running for 6.0s (412 tiles done, 27 queued) # 2秒ごとの進捗
```

単位は密（`frontier2d_sparse`）なら`cells`、compact（`frontier2d_sparse_compact`）なら`tiles`です。行そのものはどちらの経路でも同じです（2026-08-20の上流の更新まで、下の進捗はcompactでしか出ませんでした）。

後者も出ないなら伝播が回っていません。`global_sweep`と`vi_planner`の`solver`を確認してください（詳細は[`src/daifuku_config/README.md`](../../src/daifuku_config/README.md#追従窓と全域伝播)）。

## 起動・表示・ログ

### `Aborting bringup`でNav2が落ちる

ログに`… unable to be reached after 4.00s by bond`と出て、ライフサイクルマネージャが
`CRITICAL FAILURE`から自動シャットダウンする場合です。Pi 4では非合成起動時に8個の
プロセスが同時に立ち上がってloadが10〜19まで跳ね、bond形成が既定の4秒に間に合いま
せん。

`src/daifuku_config/navigation/lifecycle_bond.yaml`でタイムアウトを60秒へ延長しています。値が効いて
いるか確認してください。

```bash
ros2 param get /lifecycle_manager_navigation bond_timeout
ros2 param get /lifecycle_manager_localization bond_timeout
```

なお`use_composition:=True`にすると、参加者あたりのエンドポイント数が大きくなり
すぎて新規参加者からディスカバリできなくなるうえ、CPU飢餓でbond心拍も途絶しやすく
なります。Pi 4では既定の`False`のまま使ってください。

### RVizが表示されない

軽量な`docker/raspberrypi/`イメージにはRVizがありません。ネイティブ環境または`docker/dev/`を使ってください。

GUI付き環境では次を確認します。

- X ServerまたはWSLgが動作している
- `DISPLAY`と`WAYLAND_DISPLAY`が正しい
- Windows X Serverが外部クライアントを許可している
- Linux X11のアクセス許可を設定している

### コンテナ内で`ros2`が見つからない

Compose経由でシェルを開きます。`docker/common/entrypoint.sh`（イメージへは
`/ros_entrypoint.sh`として入ります）が環境を読み込みます。

```bash
docker compose exec ros2 \
  /ros_entrypoint.sh bash
```

### Raspberry PiでDockerビルドが停止する

メモリ不足の可能性があります。並列数を1にします。**イメージのビルドには
`--build-arg`が要ります**（環境変数の`BUILD_JOBS`は`up`のときのcolcon専用）。

```bash
docker compose build --build-arg BUILD_JOBS=1
```

### CPU使用率とloadだけがじわじわ上がる

前回の`docker compose exec`で起動したlaunchが残っている可能性があります。tmuxの
ペインを閉じたりsshが切れたりすると、launchにSIGINTが届かないまま
**コンテナのPID 1の子プロセスとして実行が続きます**。ROSでは同じ名前のノードを複数起動できるため、
`ros2 node list`は普段どおりに見え、**エラーも警告も出ません**。

```bash
# PPidが1のものが残骸（生きているexecの木はリーダのPPidが0）
docker compose exec -T ros2 ps -eo pid,ppid,etimes,args
```

2026-08-05の実機では3組が重なってload 12まで上がり、3つの`elevation_filter`だけで
1コア半を食っていました。

`/ros_entrypoint.sh`越しにlaunchを叩いていれば、次に何かを実行した時点で自動的に
止まります（止めたものはログに出ます）。素の`docker exec ... ros2 launch`では
この掃除が通らないので、**必ずentrypoint越しに叩いてください**。仕組みは
[`docker/README.md`](../../docker/README.md#前回の残骸を止める)。

その場で片付けるなら、`ros2`サービスだけを入れ替えます（ドライバは生き続けます）。

```bash
docker compose restart ros2
```

### ログを確認する

```bash
docker compose logs -f ros2
```

**このコマンドで確認できるのは`compose up`が起動した処理のログだけです。**
`docker compose exec`から`ros2 launch`を実行した場合、出力はそのコマンドを実行した
ターミナルにしか出ません（コンテナのPID 1は
`sleep infinity`なので`logs`は空のままです）。閉じてしまったあとは、コンテナ内の
`$ROS_LOG_DIR`（`/tmp/ros/log`）にあるノードごとのログを読みます。**日付のディレクトリに
入っているのは`launch.log`だけで、ノードのログはその1つ上に`<ノード名>_<PID>_<epoch>.log`
の形で並びます。**

```bash
docker compose exec ros2 ls -t /tmp/ros/log | head
docker compose exec ros2 sh -c 'cat /tmp/ros/log/lifecycle_manager_*.log'
```

生きているノードだけでよければ`/rosout`でも読めます（`ros2 topic echo /rosout`）。
ネイティブ環境ではlaunchを起動したターミナルのログを確認します。

その場で原因を特定できない場合は、走行中のデータを `ros2 bag` で記録し、あとから再生します
（`/rosout`もbagに入るので、ログを残す手段としてもこちらが確実です）。手順は
[走行を記録して再生する](recording.md)にまとめています。
