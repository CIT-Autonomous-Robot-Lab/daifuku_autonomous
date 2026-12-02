# セットアップガイド

Raspberry Pi CatとナビゲーションPCを同じROS 2ネットワークへ接続し、機体側
（`robot.launch.py`）と自律移動側（`navigation.<場所>.launch.py`、`mapping.launch.py`）を起動できる状態にするまでの手順です。

## 1. 実行環境を選ぶ

| 環境 | 向いている用途 | 手順 |
|---|---|---|
| `docker/raspberrypi/` | Raspberry Piやサーバーでの軽量・ヘッドレス実行 | [Docker環境](docker.md) |
| `docker/dev/` | Raspberry Pi Cat公式のPC環境とGUIをそろえた開発 | [GUI付き開発コンテナ](development-container.md) |
| NixOSの開発PC | Dockerを使わないビルドとRVizでの操作 | [Nixで開発環境を用意する](development-native-nix.md) |

`docker/raspberrypi/`のイメージにはRVizが入っていません。RVizを使う場合は開発PCの`docker/dev/`またはNix環境で起動してください。

Raspberry Pi 4 / 5のSDカードを一から用意する場合は、[`tools/image/`](../../tools/image/README.md)の
`create_image.py`でOSイメージの書き込みと初期設定をまとめて行えます。Docker、rtmouseカーネル
モジュール、DDS向けのカーネルパラメータなど、コンテナの外でしか設定できない項目は、
このときにまとめて設定します。

機種ごとの手順と注意点は次にまとめています。本体ドライバは自前実装
（[`src/raspicat_driver`](../../src/raspicat_driver/README.md)、`driver:=original`）と
公式実装（rtmouse + `raspimouse`、`driver:=raspimouse`）から選べます。**標準は自前実装**で、
`.env`の雛形である`.env.example`の`COMPOSE_FILE`も自前実装を指定しています。
Pi 5ではrtmouseが動かないため、自前実装のみ使えます。

- [Raspberry Pi 5で動かす](raspberry-pi-5.md)（自前実装のみ）
- [Raspberry Pi 4で動かす](raspberry-pi-4.md)（どちらも選べる。公式実装にするなら`.env`を書き換える）

## 2. 機体側を準備する

標準の自前実装（`driver:=original`）ではモーター経路を
[`src/raspicat_driver`](../../src/raspicat_driver/README.md)が持つので、機体側に別途
用意するものはありません。公式実装（`driver:=raspimouse`）や自作の機体で動かす場合は、
モータードライバと車輪オドメトリがこのリポジトリに含まれないため、次のインターフェースを
Raspberry Pi Cat側で用意してください。

| インターフェース | 型 / TF | 用途 |
|---|---|---|
| `cmd_vel`（ドライバ内の相対名） | `geometry_msgs/msg/Twist` | 速度指令の受信。自作の機体を直接つなぐ場合は `/cmd_vel_smooth`、仲裁ありなら `/cmd_vel_mux` を購読する |
| `/odom` | `nav_msgs/msg/Odometry` | 2D LiDAR構成の車輪オドメトリ |
| `/wheel/odom` | `nav_msgs/msg/Odometry` | Mid-360 + IMU構成のEKF入力 |
| `/scan_raw` | `sensor_msgs/msg/LaserScan` | 2D LiDARの未処理スキャン |
| `odom -> base_footprint` | TF | 機体の姿勢。配信元は構成によって異なる |
| `base_footprint -> センサーフレーム` | TF | センサー搭載位置 |

詳細は[LiDARとオドメトリ](lidar.md)を参照してください。

## 3. ネットワークを合わせる

機体側とPC（またはコンテナ）で、次をそろえます。

- 相互にIP到達できるネットワーク
- 同じ`ROS_DOMAIN_ID`
- `ROS_LOCALHOST_ONLY=0`
- DDSのUDPとマルチキャストを通すファイアウォール設定

Docker Desktopや専用Ethernet接続の注意点は[ROS 2ネットワーク](network.md)にまとめています。

## 4. セットアップを確認する

機体側ドライバを起動した状態で確認します。

```bash
ros2 topic list
ros2 topic hz /scan_raw
ros2 topic hz /odom
ros2 run tf2_ros tf2_echo odom base_footprint
```

Mid-360 + IMU構成では`/wheel/odom`と`/odom`の両方が`raspicat`サービス側から出ます。
ドライバが`/wheel/odom`を配信し、同じlaunchが起動するEKFが`/odom`を配信します。
`/odom`のpublisherは1つであることを確認します。

準備ができたら[利用ガイド](../usage/README.md)へ進んでください。
