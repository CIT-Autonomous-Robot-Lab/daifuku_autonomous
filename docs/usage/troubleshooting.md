# トラブルシューティング

## EMCL2が`failed to compute odom pose`／`can't get odometry info`と出る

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

## 遠隔操作しても機体が動かない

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

## 機体のトピックが見つからない

1. 機体とPC／コンテナの`ROS_DOMAIN_ID`を一致させる
2. 両側の`ROS_LOCALHOST_ONLY`が`0`であることを確認する
3. PCから機体のIPへ到達できるか確認する
4. Docker Desktopのhost networkingを有効にする
5. Windows／LinuxファイアウォールでDDS通信を許可する
6. 機体側ドライバが起動しているか確認する
7. VPNや不要なNICを一時的に切り分ける

`docker/raspberrypi/compose.common.yaml`と`docker/dev/compose.yaml`の`ROS_DOMAIN_ID`既定値は`90`です。

Pi本体のネイティブノードと同じPi上のコンテナとの間でトピックが見えない場合は、
下記のディスカバリとSHMの項目も確認してください。

WSL2から見ている場合、**3のpingが通ってもDDSが通るとは限りません**。既定のNATでは
pingとsshだけがSNATで通り、DDSは参加者が広告するロケータ（`172.31.x.x`）へ機体側から
返せないため見えません。`wslinfo --networking-mode`を確認し、
[ROS 2ネットワーク](../setup/network.md#wsl2から直接つなぐ)のbridged設定を使ってください。
`None`と表示される場合はmirroredの適用に失敗していて、WSLにNICがありません。

## ノードが現れたり消えたりする（ディスカバリが不安定）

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

## `ros2`コマンドを何度か中断したあと、そのノードだけ届かなくなる

`ros2 topic echo`や`ros2 service call`を`timeout`や`Ctrl-C`で落とすことを繰り返すと、
**グラフ上は正常なまま、データだけが流れなくなる**ことがあります。`ros2 node info`も
`ros2 topic info`も購読者数まで正しく答えるのに、`ros2 topic pub`が出した指令はノードに
届かず、`ros2 topic echo`は何も受け取りません。原因を見誤りやすいので先に疑ってください
（2026-08-04、Pi 5のraspicat_driverで遭遇。ノード側にログを仕込んでコールバックが
呼ばれていないことまで確認した）。

**そのノードのコンテナを再起動すれば直ります。** 原因は特定していません（片方向だけが
落ちること、グラフは無傷であること、再起動で戻ることまでが実測）。調べるときは
`--once`や`-t <回数>`を付けて、CLIを殺さず自分で終わらせるようにしてください。

## TFが20秒以上遅れてゴールが中断する

Pi 4で参加者が20個近くになり、すべてUDPで通信していると、購読者ごとの`sendmsg`で
カーネルが飽和します（実測でsys 57%、load 24）。TFのタイムスタンプが大きく遅れ、
Nav2のゴールが次々と中断します。

同一ホスト内の通信を共有メモリ（SHM）へ切り替えて解消します。上記のプロファイル
設定に加えて、次の2点を確認してください。

- `docker/raspberrypi/compose.common.yaml`に`ipc: host`があること（`/dev/shm`をホストと共有する）
- `docker/raspberrypi/compose.common.yaml`の`user`が、ホストのROSプロセスのuidと一致していること

Fast DDSはSHMセグメントを0644で作成するため、root権限のコンテナと非rootのホストが
混在すると互いのポートを開けません。Fast DDS 2.6にはUDPへのフォールバックがないため、
トピックがエラーも出ないまま止まります。

```bash
# ホスト側のROSプロセスのuidを確認する
id -u
ls -l /dev/shm | head
```

## Waypointパネルが`Robot: Error: follow_waypoints action server is unavailable`と出す

機体側の`waypoint_runner`がゴールを送る前に止まっているので、サーバ側が居ません。
ステータス行が`Start requested`のまま変わらないときは、`waypoint_runner`自体が居ません
（navigationが立っていないか、古いビルドです）。
`/follow_waypoints`を出すのは**`vi_planner`だけ**で、navigationの公開launchが立てます。
`robot.launch.py`だけでは出ません。

**`ros2 action list`だけではサーバの有無を判別できません。** クライアントしかない
アクションも表示されるため、RVizやパネルを開いているだけで`/follow_waypoints`が
一覧に現れます。`info`で
`Action servers:`の数を見てください（`ros2 daemon`のキャッシュが古いと同じノードが
2つに見えることがあるので、数が合わないときは`ros2 daemon stop`のあと10秒ほど待つ）。

```bash
ros2 action info /follow_waypoints   # Action servers: 1 (/vi_planner) が正
```

navigationが起動しているのに0なら、まず**`src/value_iteration3`のチェックアウトが
古い**ことを疑います。versionがブランチ名の場合、`vcs import`では上流の変更を取り込めないため、
上流を更新しても既存のクローンは
そのまま残ります（[Docker環境](../setup/docker.md#外部ソースと再起動)）。
`standalone`を知らない`vi_planner`は`compute_path_to_pose`と`follow_path`しか出さず、
**知らないパラメータを渡されてもエラーにはならない**ので、起動しているように見えます。
代わりのアクションサーバは立たないため、巡回できません。
確かめるのは起動ログの`actions=`の行です。

```
vi_planner: ready (solver=..., actions=compute_path_to_pose + follow_path
            + navigate_to_pose + follow_waypoints (standalone: no Nav2 nodes), 10Hz)
```

`+ navigate_to_pose + follow_waypoints`が無ければ古いバイナリです。

```bash
git -C src/value_iteration3 pull   # 実機の側で。ホストの作業用クローンとは別物
docker compose up -d               # 差分ビルド。リポジトリルートから叩くこと
```

## 古いWaypointパネルから巡回できない

現在は機体側の`waypoint_runner`が`/follow_waypoints`へ送ります。古いプラグインが
`/navigate_through_poses`へ送っている場合、そのサーバは存在しません。
RVizを起動している開発コンテナで`daifuku_waypoint_manager`を建て直してください。

```bash
ros2 action info /follow_waypoints
ros2 node info /vi_planner
```

ゴールを受けてから中断する場合は、TFの遅延と地図・ゴール座標の不一致を確認します。

## `Aborting bringup`でNav2が落ちる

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

## Mid-360のスキャンが「古すぎる」と拒否される

`message filter dropping message` や、TF・コストマップでスタンプが未来／過去に
ずれている旨のログが、起動から数分後に出る場合です。Mid-360の時計がPiのシステム時計から
ずれています。一度PTPで同期したMid-360は、マスターが止まると自分の時計のまま
動き続けます。まずPi 5のgPTPマスターが動いているか確認してください
（[時刻同期](../setup/lidar.md#時刻同期)）。

```bash
systemctl is-active livox-phc2sys livox-ptp4l
```

`lidar:=mid360`では`daifuku_perception`の`src/restamp_scan.py`が受信時刻でスタンプを
打ち直します（**navigation / mapping が立てる段**）。中継が動いているか確認してください。

```bash
ros2 node list | grep restamp_scan
ros2 topic hz /scan_mid360_prestamp
ros2 topic hz /scan_raw
```

`/scan_mid360_prestamp`だけが流れて`/scan_raw`が止まっている場合は、中継ノードが
起動していません。中継は他のノードと同じ`Node`（`lib/daifuku_perception/restamp_scan.py`）
なので、実行ファイルが無ければ**launchごとエラーで止まります**。エラーを出さずに
`/scan_raw`だけが欠けることはないので、まず`ros2 launch`のログを見てください。
ログで分からなければ、実行ファイルの置き場を確認します。

```bash
ls $(ros2 pkg prefix daifuku_perception)/lib/daifuku_perception/
```

見つからなければ、`restamp_scan.py`を`install(PROGRAMS)`へ足す前の`install/`が
残っています。`colcon build`を
やり直してください（`docker/raspberrypi/`では`docker compose up`）。

なお`lidar_driver:=false`（シミュレータやバッグ再生）では中継そのものを挟まず、
`pointcloud_to_laserscan`が`/scan_raw`へ直接出します。この構成では
`/scan_mid360_prestamp`は流れないので、上の切り分けは当てはまりません。

## EMCL2の推定姿勢がその場で回転する

RESETのログが毎スキャン出て、推定姿勢が回り続ける場合です。非貫通率（alpha）が
`alpha_threshold`を下回り続け、膨張リセットとセンサーリセットが常時発動しています。

根本原因は地図と実環境の不整合です。実測では有効ビームの28%が地図上の壁を貫通して
おり、alphaが0.0〜0.4に張り付いていました。

1. RVizでスキャンと地図の壁が重なるか確認する。**表示は`Map (localization)`のほう**
   （既定でオン。`Map (navigation)`は`/map`＝経路計画用の地図で、そちらは手で壁を
   描き足したり回廊の外を塗り潰したりしてある。[自律移動](navigation.md#地図は2枚)）
2. ずれている場合は[地図作成](mapping.md)からやり直す
3. 地図を取り直すまでの暫定処置として、`alpha_threshold`を下げ、
   `expansion_radius_orientation`を狭め、`sensor_reset: false`にしてリセットを抑制する。
   この3つは地図固有の値なので、断片の`src/daifuku_config/localization/emcl2.yaml`ではなく
   `src/daifuku_config/sites/19f/overrides.yaml`に置く（19Fの地図では設定済み）

現在の設定値と背景は[設定リファレンス](configuration.md#自己位置推定の暫定設定)を
参照してください。地図を取り直したあとは既定寄りの値へ戻してください。

## `/scan`が配信されない

**`/scan`を出すのは`raspicat`サービス（`robot.launch.py`）です。** 下の3つの
引数もそちらのもので、navigationやmappingのlaunchへ渡しても何も
起きません（Dockerでは`.env`の`LIDAR`が`lidar:=`に展開されるので、変更後は
`docker compose up -d`）。

- まず`raspicat`サービスが上がっているか確認する（`docker compose logs raspicat`）
- 2D LiDARドライバ（`lidar:=2d`では`urg_node`）が`/scan_raw`へ出しているか確認する
- `lidar:=2d`または`lidar:=mid360`が構成と一致しているか確認する（既定は`mid360`）
- 上流から順に確認する。2D LiDARは`/scan_raw` → `/scan`、Mid-360は`/livox/lidar` →
  `/scan_mid360_prestamp` → `/scan_raw` → `/scan`
- フィルタを切り分けるため`scan_filter_enabled:=false`を試す

## Mid-360で`bind failed`になる

`src/daifuku_config/robot/sensors/MID360_config.json`の`host_net_info`に設定したIPが、ROS 2ノードを動かすPCの対象NICへ実際に割り当てられているか確認します。LiDAR本体IPも同一セグメントに合わせます。

## TFが競合または不安定になる

**静止しているのに姿勢が細かく震える／追従を始めた瞬間に機体が回り出す**なら、
`odom -> base_footprint`と`/odom`を2つのノードが出しています。EKFと車輪ノードが同時に
配信すると、tf2は届いた順に上書きするので姿勢が2つの答えのあいだで振動します。
**エラーも警告も出ません**（2026-08-05の実機の症状がこれでした）。

```bash
ros2 topic info /odom          # Publisher count: 1 が正。2 なら二重配信
ros2 topic hz /wheel/odom      # use_mid360_imu:=true のときだけ出る
ros2 run tf2_ros tf2_echo odom base_footprint
```

**launch引数の食い違いではこの状態になりません。** `use_mid360_imu`は
`robot.launch.py`1つに閉じていて、同じlaunchがドライバとEKFの両方を立てるためです
（navigationとmappingのlaunchはこの引数を持ちません）。それでも
publisherが2つあるなら、`robot_bringup`が二重に走っている疑いがあります——`docker exec`の
残骸が代表格です。

```bash
docker compose exec raspicat ps -ef | grep ekf_node
```

> 2026-08-07より前はEKFが`navigation`側にあり、`robot_bringup`と`navigation`の片方にだけ
> `use_mid360_imu:=`を書くとこの状態になりました。EKFを機体側へ移したのでその穴は
> ありません。

切り替えは`.env`の`USE_MID360_IMU`で行ってください（変更後は`docker compose up -d`。
環境変数は起動時にしか読まれません）。配線の詳細は
[LiDARとオドメトリ](../setup/lidar.md#imuと車輪オドメトリ)。

逆に**`odom -> base_footprint`がまったく出ない**ときは、`raspicat`サービスが
立っていないか、その中でEKFが上がっていません（`docker compose logs raspicat`）。
このTFを出すのは`robot_bringup`が`include`するEKFで、navigation側では
ありません。

センサーTFもURDFと`publish_lidar_tf:=true`の両方から配信しないでください。

**ヨーだけがゆっくり回り続ける**場合はジャイロのバイアスです。起動時に機体が動いて
いるとバイアスを測れず、`prepare_mid360_imu`が`still moving, so the gyro bias is not
measured yet`を出したまま補正なしで通します。この個体の実測は+0.800 deg/s
（=48 deg/min）で、放置すると走行に効く大きさです。静止させて立て直すか、値を
`gyro_bias`に固定してください。

## RVizが表示されない

軽量な`docker/raspberrypi/`イメージにはRVizがありません。ネイティブ環境または`docker/dev/`を使ってください。

GUI付き環境では次を確認します。

- X ServerまたはWSLgが動作している
- `DISPLAY`と`WAYLAND_DISPLAY`が正しい
- Windows X Serverが外部クライアントを許可している
- Linux X11のアクセス許可を設定している

## CPU使用率とloadだけがじわじわ上がる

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

## コンテナ内で`ros2`が見つからない

Compose経由でシェルを開きます。`docker/common/entrypoint.sh`（イメージへは
`/ros_entrypoint.sh`として入ります）が環境を読み込みます。

```bash
docker compose exec ros2 \
  /ros_entrypoint.sh bash
```

## Raspberry PiでDockerビルドが停止する

メモリ不足の可能性があります。並列数を1にします。**イメージのビルドには
`--build-arg`が要ります**（環境変数の`BUILD_JOBS`は`up`のときのcolcon専用）。

```bash
docker compose build --build-arg BUILD_JOBS=1
```

## 価値反復の最初の経路計算が遅い

新しいゴールでは地図全体の価値関数を解くため、数秒から数十秒かかる場合があります。ログで計算時間を確認してください。同じゴールへの再計画はキャッシュされます。

## 通路を塞いでも`/value_function`が変わらない

`vi_planner`は狭域（追従の窓）で上げた値を全域へ広げますが、確かめるときに引っかかるところが2つあります。

まず**見るトピック**です。RVizで走行中に動いて見えるのは`/local_window_value`（追従の窓）だけで、これは機体と一緒に動きます。離れると下から`/value_function`が出てくるため、**上げた値が上書きされたように見えます**。`/value_function`は掃きスレッドが2秒ごとに出し直しますが、それには`global_sweep: true`と`value_publish_interval_ms`が正であることの両方が要ります（`--show-args`ではなく`ros2 param get /vi_planner global_sweep`で確認）。`value_publish_interval_ms: 0`だと出すのが伝播の完了時だけになりますが、壁沿いを走っているあいだは毎tick次の伝播が積まれて完了しないので、**エラーも警告も出ないまま全域スライスが固まったまま**になります。

次に**塞ぎ方**です。スキャンが置くのは壁ではなくコストなので、通路の一部だけを塞いでも脇を抜けられるなら遠方の値はほとんど上がりません（host実測で+0.75ステップ＝`cost_drawing_threshold: 60`なら色1段）。幅いっぱいを塞ぐと桁が変わります（同13→38ステップ）。迂回できるなら上がらないのが正しい挙動です。

伝播が動いているかはログで見ます。走行中は壁が窓に入るたびに次の伝播が積まれるので、**上の行はまず出ません**。

```
vi_planner: global propagation settled in 3.4s (358 tiles)                  # 待ち行列が空になった
vi_planner: global propagation running for 6.0s (412 tiles done, 27 queued) # 2秒ごとの進捗
```

単位は密（`frontier2d_sparse`）なら`cells`、compact（`frontier2d_sparse_compact`）なら`tiles`です。行そのものはどちらの経路でも同じです（2026-08-20の上流の更新まで、下の進捗はcompactでしか出ませんでした）。

後者も出ないなら伝播が回っていません。`global_sweep`と`vi_planner`の`solver`を確認してください（詳細は[`src/daifuku_config/README.md`](../../src/daifuku_config/README.md#追従窓と全域伝播)）。

## ログを確認する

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

その場で追いきれない破綻は、走行中に`ros2 bag`へ録っておいて後から再生します
（`/rosout`もbagに入るので、ログを残す手段としてもこちらが確実です）。手順は
[走行を記録して再生する](recording.md)にまとめています。
