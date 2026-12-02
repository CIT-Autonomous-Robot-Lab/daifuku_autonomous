# LiDARとオドメトリ

**LiDARのドライバとEKFを起動するのは機体側の`robot.launch.py`です**（実装は`daifuku_robot`）。
ドライバとEKFは`docker compose up`で常駐するため、navigationとmappingの公開launchは
生データ（`/livox/lidar`・`/livox/imu`、`lidar:=2d`なら`/scan_raw`）と`/odom`を
受け取ります。手元で機体側のlaunchを単独で起動するときは、先に次を実行してください。

```bash
ros2 launch daifuku_bringup robot.launch.py
```

内訳は`daifuku_robot`の`lidar_bringup.launch.py`（LiDARドライバと取り付け位置の静的TF）と
`odom_fusion.launch.py`（車輪＋IMUのEKF）の2つで、どちらも単独で起動できます。

`daifuku_perception`にあるのは`/scan`を生成する処理（`scan_pipeline.launch.py`）だけで、
navigation / mappingが include します。

`lidar:=2d|mid360`でセンサー構成を切り替えます。既定は本機の構成に合わせて`mid360`
です。どちらも入力を`/scan_raw`へ集約し、角度フィルタ後の`/scan`をSLAMとNav2へ
渡します。

**この経路は2つのlaunchに分かれています。** センサーのドライバ（`urg_node` /
`livox_ros_driver2`）は`robot.launch.py`（`docker compose up`で常駐）、
点群を`/scan`に変える段（仰角フィルタ・`pointcloud_to_laserscan`・`restamp_scan`・
角度フィルタ）は`daifuku_perception`の`scan_pipeline.launch.py`で、navigationとmappingの
公開launchが include します。場所ごとに変わる値（帯と仰角）を使うのは`/scan`を生成する
処理だけなので、機体側の常駐launchには場所を指定する必要がありません。
**両方のlaunchで`lidar:=`と`lidar_driver:=`を揃えてください。** 既定値は環境変数
`LIDAR` / `LIDAR_DRIVER`から読み込むので、変更する値を`.env`に1行書けば揃います。
値が食い違うとエラーも警告も出ないまま`/scan`が空になります。

Mid-360では、仰角フィルタ内で後方の直方体に入る点群を除去します。
LiDAR原点で前が+x、左が+y、上が+zとして、境界を含む次の範囲を消します。

- x: -0.45〜0.00 m（LiDAR位置から後方45 cm）
- y: -0.18〜+0.18 m（左右各18 cm、幅36 cm）
- z: -0.275〜+0.55 m（取り付け高さから下27.5 cm〜上55 cm、高さ82.5 cm）

設定は`src/daifuku_config/perception/mid360_elevation.yaml`の
`exclusion_box_enabled`と`exclusion_box_min_*`・`exclusion_box_max_*`です。
仰角を重力方向で判定するときも、ボックスは入力のセンサー座標に固定します。
出力は`/livox/lidar_elevation`で、生点群`/livox/lidar`はそのままです。
`elevation_filter:=false`ではボックス除去も無効になります。

後段の`scan_filter_enabled`はMid-360では既定で無効です。
2D LiDARでは既定で有効にし、`src/daifuku_config/perception/scan_filter.yaml`の
後方80度（+140度から-140度まで、±180度をまたぐ範囲）の除去を使います。
つくば2025の専用スキャン構成は、従来の機体周囲のスキャンボックスを使います。

センサーごとのトピックの流れは次のとおりです。

縦線（`|`）の左が機体（常駐）、右が`scan_pipeline`（navigation /
mapping）の受け持ちです。

```text
2D LiDAR      : urg_node → /scan_raw | → 角度フィルタ → /scan
Mid-360       : /livox/lidar | → elevation_filter.py（仰角フィルタ）
                → /livox/lidar_elevation → pointcloud_to_laserscan
                → /scan_mid360_prestamp → restamp_scan.py
                → /scan_raw → relay → /scan
IMU（Mid-360）: /livox/imu → imu_throttle（BEST_EFFORT、最大50Hz）
                → /livox/imu_throttled → prepare_mid360_imu.py
                → /imu/mid360 ┐
                              ├ ekf_node
                車輪ドライバ → /wheel/odom ┘
                → /odom、odom → base_footprint
```

IMUだけを間引くのは、rclpyがメッセージを受信するたびに処理負荷がかかるためです。
生の200 Hzのデータを`prepare_mid360_imu.py`に直接渡すと、Pi 4で1コアの24%を使い、そのうち自前の計算は
1.7ポイントしかありません（残りは受信21ポイント・送信2.4ポイント。2026-08-09実測）。
C++の`imu_throttle`で最大50 Hzに間引き、Python側の受信負荷を抑えます。
入出力はBEST_EFFORT・深さ1で、古いIMUの再送待ちを避けます。元のスタンプや測定値は変えません。
EKFは`frequency: 30.0`なので、この入力周期で足ります。
IMUの測定時刻が車輪より0.2秒以上古くなると、`prepare_mid360_imu.py`は
車輪の積算姿勢の差分から求めたヨー角速度を`/wheel/yaw_fallback`へ出します。
車輪速度の瞬間値は使いません。新しいIMUが届くと代替入力を止め、EKFは
リセットせずにIMUへ戻ります。点群が復帰するまでは従来どおり、地図補正の鮮度で追従を判断します。

**LiDARの帯（仰角と高さ）は場所ごとの`sites/<場所>/overrides.yaml`にあります。** navigationは
場所のlaunch（`navigation.<場所>.launch.py`）を選べばその値になり、mappingは`overrides:=<場所>`を
渡します。設定を読むのはnavigation / mappingが include する処理なので、
navigation / mappingを起動し直すと反映されます。

`elevation_filter:=false`にすると仰角フィルタは立たず、`/livox/lidar`が
`pointcloud_to_laserscan`へ直接入ります（relayは挟みません）。

### 仰角フィルタ（勾配のある場所向け）

`pointcloud_to_laserscan`の`min_height`は接地面からの**固定の高さ**で切るため、
勾配のある床を除外できません。相対傾斜αの床は`min_height / tan α`の先で必ず高さ帯に入り、
地図にない壁として検出されます。下限を上げればその壁が現れる距離を延ばせますが、
下限より低い障害物はcostmapから消え、近距離はセンサーの垂直FOVから外れて死角になります。

`elevation_filter.py`はセンサー原点からの**仰角**で切ります。切り出しの下限が距離に
比例する（`base_footprint`で見ると`lidar_z + 距離 × tan(min_elevation_deg)`）ので、
床も天井も遠方では仰角0度へ収束することを使い、`min_elevation_deg`より緩い勾配を
**どの距離でも入らない**ようにします。近くほど下限が低いので、低い障害物もcostmapに
残ります。

代償は、見える最大距離が対象の高さで決まることです。

```text
最大距離 = (対象の高さ − lidar_z) / tan(min_elevation_deg)
```

`min_elevation_deg: 5.0`・`lidar_z: 0.275`なら、高さ3mの壁は31m、5mの壁は54mまでです。
`min_elevation_deg`より急な勾配には効きません（高さで切るより早く入ってきます）ので、
実機で偽の壁が出る距離dを測り、`α = atan(1.0/d)`より上に設定してください。

角度を0度より上げるときは、`pointcloud_to_laserscan`の`max_height`と`range_max`も
あわせて調整します。実効下限は距離とともに上がります。実効下限が`max_height`を超えると
高さ帯に入る点がなくなるため、`range_max`を伸ばしても、その距離より先の点はエラーや
警告なしに除外されます（5度なら70m先の実効下限は6.40m）。

**19Fと津田沼の設定では下限が0度なので、この組は効いていません。**
0度は搭載高の水平面そのもの＝断片の
`min_height: 0.275`と同じ切り方なので、仰角フィルタは実質素通しで、帯は全距離で
`min_height`〜`max_height`のままです。津田沼の高さ帯の設定は
`src/daifuku_config/sites/tsudanuma/overrides.yaml`にあります。

`range_max`の既定はセンサの測距上限に合わせた70m（反射率80%で70m、10%では40m）です。
ただし実際に70mを使うのは`emcl2`だけで、costmapは`obstacle_max_range: 2.5`、
SLAMは`max_laser_range: 10.0`で頭打ちになります。

## 2D LiDAR

`lidar:=2d`を指定すると、raspicatのURG（`urg_node`の`urg_node_driver`）が起動します。
パラメータは`raspicat_bringup`の`config/urg_<urg_interface>.param.yaml`（既定は
`urg_serial.param.yaml`。`/dev/ttyACM0`、`laser_frame_id: lidar_link`）で、出力は
`/scan_raw`へremapされます。

```bash
ros2 launch daifuku_bringup robot.launch.py lidar:=2d
```

Ethernet接続のURGでは`urg_interface:=ethernet`を指定します。別のパラメータファイルを
使う場合は`urg_params_file:=/path/to/urg.param.yaml`を渡します。

`docker/raspberrypi/`環境でLiDARを立てるのは`raspicat`サービスです。このサービスは
モータ制御の都合で`/dev`を丸ごとマウントし`device_cgroup_rules: c *:* rwm`を持って
いるので、**シリアル接続のURGでも追加のデバイス設定は要りません**。見えているかは
`docker compose exec raspicat ls -l /dev/ttyACM0`で確認できます。

イメージには`ros-humble-urg-node`が要ります。入っていない場合は
`docker compose build`からやり直してください。

別の2D LiDARを使う場合は`lidar_driver:=false`でドライバの起動を止め、そのLiDARの出力を
`/scan_raw`へremapして自分で起動してください。

```bash
ros2 run <2d_lidar_package> <2d_lidar_node> \
  --ros-args -r scan:=/scan_raw
```

機体側の車輪ノードは次を配信します。

- `/odom`
- `odom -> base_footprint` TF
- `base_footprint -> LiDARフレーム` TF（通常はURDFから配信）

## Mid-360

### IPアドレス

`src/daifuku_config/robot/sensors/MID360_config.json`を実ネットワークに合わせます。

- `host_net_info`内の4個の`*_data_ip`: ドライバを動かすPCの固定IP
- `lidar_configs[0].ip`: Mid-360本体のIP

### 時刻同期

Mid-360の点群のスタンプは、同期の有無で意味が変わります。gPTPで同期していれば
センサーが点を取った時刻、同期していなければ`livox_ros_driver2`がパケットを受け取った
時刻です（パケットヘッダの`timestamp_type`が1か0か）。

Pi 5ではPiをgPTPマスターにして、Mid-360をPiのシステム時計に合わせます。
`tools/image/provision.sh`が`linuxptp`と次の2つのsystemdサービスを入れます（実体は
`tools/image/ptp/`）。Mid-360はマスターを見つけると自動で同期するので、センサー側の
設定はありません。

- `livox-phc2sys`: eth0のハードウェア時計（PHC）をシステム時計へ追従させます。
- `livox-ptp4l`: eth0でgPTPマスターとして時刻を配ります。

**一度同期したMid-360は、マスターが止まってもPTPの時刻のまま動き続けます。**
ドライバは受信時刻へ戻らないので、センサーの時計がずれてもそのままスタンプに出ます。
2つのサービスは止めないでください。

確認は次のとおりです。`/livox/lidar`のスタンプはフレームの先頭の時刻なので、
受信時の年齢は1フレーム分の約0.1秒になります。時間がたってもこの値が増えなければ
同期できています。2026-12-02に実機で測ったところ、パケットの時刻から受信までは
中央値約1.2 msで、2分空けても変わりませんでした。

```bash
systemctl is-active livox-phc2sys livox-ptp4l   # どちらも active
journalctl -u livox-phc2sys -n 5                # sys offset が数十 ns 程度
ros2 topic echo --once /livox/lidar --field header.stamp; date +%s.%N
```

Pi 4のeth0（bcmgenet）はハードウェアタイムスタンプを持たないので、`provision.sh`は
入れません。`ptp4l -S`（ソフトウェアタイムスタンプ）での同期は未確認です。

### タイムスタンプの打ち直し

`lidar:=mid360 lidar_driver:=true`のときだけ、`daifuku_perception`の
`src/restamp_scan.py`が`/scan_mid360_prestamp`を購読し、受信時刻でスタンプを
打ち直して`/scan_raw`へ再配信します。Mid-360の時計がPiからずれる対策として
入れたものです。上の時刻同期が動いていれば打ち直す必要はなく、取得時刻を約0.1秒
遅い受信時刻へ置き換えるだけです。EMCL3Dは打ち直しを通らない点群
（`/livox/lidar_elevation`）を読むので、同期の有無がそのまま効きます。
シミュレータやバッグ再生（`lidar_driver:=false`）では中継を挟まず、
`pointcloud_to_laserscan`が`/scan_raw`へ直接出します。

中継は`prepare_mid360_imu.py`・`joy_teleop.py`と同じく通常の
`Node`として起動します（`lib/daifuku_perception/restamp_scan.py`。トピックは相対名の
`scan_in` / `scan_out`で、launch側が remap します）。実行ファイルが無ければlaunchごと
エラーで止まるので、古い`install/`が残っていても黙って`/scan_raw`だけが欠けることは
ありません。切り分けは
[トラブルシューティング](../usage/troubleshooting.md#mid-360のスキャンが古すぎると拒否される)を
参照してください。

### センサーTF

`base_footprint -> livox_frame`はURDFから配信することを推奨します。URDFから配信していない場合は、実測した搭載位置と姿勢をlaunch引数で渡し、暫定的に配信できます。位置はメートル、姿勢はラジアンです。

```bash
publish_lidar_tf:=true \
lidar_x:=0.0 lidar_y:=0.0 lidar_z:=0.275 \
lidar_roll:=0.0 lidar_pitch:=0.0 lidar_yaw:=0.0
```

`lidar_z`の既定値は0.275で、この機体の実測値（接地面からMid-360まで275mm、2026-08-03実測）です。上の例は既定と同じ値を明示しているだけなので、この機体では省略できます。

同じTFをURDFとlaunchの両方から配信しないでください。

### IMUと車輪オドメトリ

Mid-360ではIMU融合が**既定で有効**です（`use_mid360_imu`、既定`true`）。`odom ->
base_footprint`と`/odom`の所有者はEKFで、EKFが車輪の並進速度とMid-360のZ軸角速度を
融合して両方を出します。車輪ノードは生値を`/wheel/odom`へ出すだけの立場です。
`false`にすると2D LiDAR構成と同様に、車輪ノードが`/odom`と`odom -> base_footprint`を
自分で配信する形に戻ります。

この引数を指定するのは`robot.launch.py`だけです。同じlaunchがドライバと
EKF（`odom_fusion.launch.py`）の両方を起動するため、**片方だけを切り替えることはできません**。
`true`のときだけドライバの`odom`を`/wheel/odom`へremapし、TF配信を止めます（自前実装は
`publish_tf: false`、公式実装は`publish_tf`を持たないのでノードの`/tf`を
`/wheel/tf_unused`へ捨てます）。

> 2026-08-07より前はEKFが`lidar_bringup`側（ナビゲーションが起動する側）にあり、
> `robot_bringup`と`navigation`の両方へ同じ値を渡さないと壊れました。ナビゲーション側
> だけ`true`にするとEKFが入力を得られないまま`/odom`とTFの配信元が二重になり、
> **エラーも警告も出ませんでした**。2026-08-05の実機では静止中に姿勢が細かく震え、
> ウェイポイント追従を始めた瞬間に機体が回り出しました。EKFを機体側へ移したので
> この穴はありません。

**`lidar:=2d`と`use_mid360_imu:=true`は同時に指定できません**（起動時にエラーで
止まります）。URGにIMUは無いので、通すとEKFが`imu0`を一度も受け取らないまま車輪だけで
回り、融合しているつもりで融合していない状態になります。

### 切り替えは`.env`で

**既定値は環境変数`USE_MID360_IMU`から取ります**。読むのは`raspicat`サービス1つだけ
です。

```bash
# リポジトリルートの .env
USE_MID360_IMU=false
```

```bash
docker compose up -d   # 環境変数は起動時に読まれるのでコンテナを作り直す
```

`true` / `false`のほか`1` / `0` / `yes` / `no` / `on` / `off`も受けます。**読めない値は
起動時にエラーで止まります**（既定へ黙って落とすと、`USE_MID360_IMU=TRUE`のつもりが
違う構成で走ってしまうため）。launch引数`use_mid360_imu:=`を明示すればそちらが勝ちます。

### ジャイロのバイアス

**機体の電源投入時（`docker compose up`とPiの再起動）は静止させておいてください。**
EKFは常駐する`raspicat`サービスの一部になったので、**測定のタイミングは
navigationを立てるときではなくbootのとき**です。Mid-360のジャイロには大きな電源投入時
バイアスがあり、この個体はZ軸で+0.013960 rad/s（+0.800 deg/s、5001サンプル、2026-08-05実測）
でした。放置すると静止しているだけで48 deg/minヨーが回ります。`robot_localization`は
センサのバイアスを推定しないので、`prepare_mid360_imu`が起動後の静止区間から測って
引きます（`src/daifuku_config/robot/sensors/mid360_ekf.yaml`の`prepare_mid360_imu`節）。
測定はメッセージ駆動（静止した100サンプルが溜まるまで待つ）なので、IMUが後から来ても
取りこぼしません。100サンプルは間引き後の44 Hzで2.3秒です。

測れたかはログで分かります。

```
prepare_mid360_imu: gyro bias = [+0.000112, -0.000305, +0.013960] rad/s
                    (z = +0.800 deg/s = 48.0 deg/min of yaw if left in), ...
```

動いていて測れないあいだは`still moving, so the gyro bias is not measured yet`が出ます。
値が分かっているなら`estimate_gyro_bias: false` + `gyro_bias: [x, y, z]`で固定できます。

## スキャンフィルタを変更する

恒久的に除外角度を変える場合は`src/daifuku_config/perception/scan_filter.yaml`の
`angle_min`と`angle_max`をラジアンで編集します。別ファイルを使う場合は、角度フィルタを
起動する**`navigation`か`mapping`**に渡します。

```bash
ros2 launch daifuku_bringup navigation.19f.launch.py \
  scan_filter_params_file:=/path/to/scan_filter.yaml
```

一時的に無効化する場合は、次のように指定します。

```bash
ros2 launch daifuku_bringup navigation.19f.launch.py scan_filter_enabled:=false
```

角度だけを変えたいならファイルごと渡さずに済みます。場所の`overrides`は`perception/`の
パラメータファイルにも重なるので、変えたいキーだけを書けます。行き先は
**パッケージ名とノード名**で決まるので、節の名前はファイル名ではありません。

```yaml
daifuku_perception:
  scan_to_scan_filter_chain:   # -> perception/scan_filter.yaml
    ros__parameters:
      filter1:
        params:
          angle_min: 2.705260341
          angle_max: -2.705260341
```

`pointcloud_to_laserscan`（`perception/mid360_scan.yaml`）も同じです。
機体側（`daifuku_robot:`）に書くのは`ekf_filter_node`（`robot/sensors/mid360_ekf.yaml`）と
`urg_node`（`urg_params_file`が指すファイル）です。
JSONの`MID360_config.json`だけは対象外で、こちらは`mid360_config:=`でファイルごと
差し替えます。行き先の決まりかたは[設定](../usage/configuration.md)の
「上書き（overrides）の行き先」にあります。

## 確認コマンド

```bash
# 共通
ros2 topic hz /scan_raw
ros2 topic hz /scan

# Mid-360 + IMU
ros2 topic hz /livox/lidar
ros2 topic hz /livox/imu
ros2 topic hz /imu/mid360
ros2 topic hz /scan_mid360_prestamp
ros2 topic hz /wheel/odom
ros2 topic hz /odom
ros2 run tf2_ros tf2_echo odom base_footprint
```

2D LiDARでは`/scan_raw`がセンサー入力です。Mid-360ではセンサー入力が
`/scan_mid360_prestamp`、スタンプを打ち直した結果が`/scan_raw`になります。いずれの
構成でも、SLAM/Nav2への入力は`/scan`です。

Mid-360の起動時に`bind failed`となる場合は、設定したホストIPが対象NICへ
実際に割り当てられているか確認してください。
