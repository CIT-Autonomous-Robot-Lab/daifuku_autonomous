# Raspberry Pi 5 で動かす

Raspberry Pi 5 では rtmouse カーネルモジュールが動かないので、本体ドライバは
自前実装（[`src/raspicat_driver`](../../src/raspicat_driver/README.md)、
`robot.launch.py` の `driver:=original`）だけが選べます。ナビゲーション側は
Pi 4 と同じです。**このドライバがリポジトリの標準**で、Pi 4 でも同じものを選べます
（[Raspberry Pi 4 で動かす](raspberry-pi-4.md)）。

## なぜ差し替えが要るのか

rtmouse（[`rt-net/RaspberryPiMouse`](https://github.com/rt-net/RaspberryPiMouse)）は
BCM2711 のレジスタを `0xfe000000` 基点で `ioremap()` して、GPIO・PWM・クロック
マネージャの 3 ブロックを直接読み書きします（`src/drivers/rtmouse_gpio.c` の
`gpio_map()`）。Pi 5 は BCM2712 + **RP1** サウスブリッジで、40 ピンヘッダの
GPIO / PWM / SPI / I2C はすべて PCIe の先の RP1 側にあります。この物理アドレスには
何もないので、`insmod` が成功しても、そのアドレスへの書き込みは反映されません。

このワークスペースでは Pi 5 に rtmouse を入れず、自前ドライバを使います。

動かないのはレジスタに直接書き込む GPIO と PWM だけで、SPI と I2C はカーネルの
サブシステム API 経由なのでそのまま使えます。そこで、カーネルモジュールを移植する
代わりに、**モータ経路だけをユーザ空間から制御する ROS 2 ノード**を用意しました。

## 何が置き換わるか

| | 公式実装 (`driver:=raspimouse`) | 自前実装 (`driver:=original`) |
| --- | --- | --- |
| ステップクロック | rtmouse が BCM PWM の RNG/DAT を直書き | RP1 の PWM を `/sys/class/pwm` 経由（GPIO12 → ch0、GPIO13 → ch1） |
| 方向・モータ電源 | rtmouse が GPSET/GPCLR を直書き | `/dev/gpiochip*` のキャラクタデバイス（GPIO16 / 6 / 5） |
| パルスカウンタ | rtmouse が `/dev/rtcounter_*` を出す | `/dev/i2c-1` の 0x10 / 0x11 を直読み |
| ROS ノード | `raspimouse`（raspimouse2） | `raspicat_driver`（同名パッケージ） |
| Pi 5 で | 動かない | これを使う |

自前実装は公式実装と同じモータ制御のインターフェースを備えています。`cmd_vel` を
購読し、`odom` と `odom -> base_footprint` TF を配信し、`motor_power` サービスを持つ
lifecycle ノードなので、Nav2・EKF・emcl2 の設定は一切変わりません。
追加したのは `/motor_power_state` 1 つだけで、購読する側は無くても動くように書いてあります。

LED・ブザー・スイッチも同じ型で出します（`/leds`・`/buzzer`・`/switches`）。**測距
センサだけは用意しません**（基板の SPI 側 AD にぶら下がっていて、このワークスペースの
中に `/light_sensors` を読むものが無いため）。ブザーは既定ではソフト生成で、Pi 5 なら
PWM チャネルに載せ替えられます（手順と理由は
[`src/raspicat_driver/README.md`](../../src/raspicat_driver/README.md)）。

## 公式実装との意図的な違い

- **エンコーダと指令パルスを別のパラメータで数えます。** この機体は車輪 1 回転が
  エンコーダ 1073 パルス・指令パルス 447 回で、**2.4 倍違います**（2026-08-08 に床の上で
  実測。浮かせて数えた 2026-08-04 の 1118 / 570 を置き換えたもの。由来は
  [`src/daifuku_config/README.md`](../../src/daifuku_config/README.md)）。`odom` は
  `pulses_per_revolution`、`cmd_vel` → 指令周波数は `steps_per_revolution`。
  上流の `raspimouse_component.cpp` は換算側に 400.0 を直書きしていてパラメータは
  オドメトリ側にしか効かないので、公式実装だとこの機体は指令の 89%（400 / 447）で
  走ります。
- パルスカウンタが生きているとき、`odom` の Twist は**指令値ではなく実測値**です。
  `src/daifuku_config/robot/sensors/mid360_ekf.yaml` はこのメッセージから vx と vyaw だけを取るので、
  指令値を入れると自分の出力でループを閉じることになります。
- `odom_hz` の既定は 50.0（raspimouse は 100.0）。1 周期あたり I2C を 6 トランザク
  ション使うので、62.5 kHz のバスの占有率を半分に落としてあります（カウンタ 1 個に
  つき 3 回。上位バイトで下位バイトを挟んで桁上がりを検出するため）。
- `publish_tf` パラメータがあります。EKF に `odom -> base_footprint` を出させる構成
  （`use_mid360_imu:=true`）では `false` になります（TF は区間ごとに所有者を 1 つだけに
  する）。渡すのは `robot.launch.py` なので、手で書き換える必要はありません。
  公式実装にはこのキーが無いため、launch がノードの `/tf` を未使用のトピックへ remap
  します。

## rtmouse の固着は起きない

`src/daifuku_config/README.md` に書いてあるとおり、rtmouse は I2C が 1 回タイムアウトすると
カーネルの mutex を握ったままになり、`/dev/rtcounter_*` を読む者が全員 D 状態で
固着して**リブートでしか復旧しません**。

このノードでは同じことが起きません。ユーザ空間の `ioctl` はエラーを返して戻って
くるだけで、カウンタの読み出しは専用のコールバックグループで走ります。連続
`counter_error_limit` 回失敗すると `cmd_vel` の積分に切り替え、`counter_retry_period`
ごとに再試行して、応答が戻れば自動でエンコーダに復帰します。I2C が詰まっている
あいだも `cmd_vel` からモータへの制御は続きます。

**ただし無害ではありません。** カウンタの読み出しは `odom` の発行と同じコール
バックの中にあるので、I2C が 1 回タイムアウトするとその周期の `odom` と
`odom -> base_footprint` TF が**バスのタイムアウト（実装により 1 秒前後）だけ遅れ
ます**。`counter_error_limit: 5` なら、`cmd_vel` の積分に切り替わるまで最大 5 回遅れます。
`controller_server` の `transform_tolerance` は 1.0 なので、ここは余裕がありません。
実機で I2C エラーが出るようなら `counter_error_limit` を 1〜2 に下げてください。

姿勢が飛ばないことだけは保証しています。周期が `5 / odom_hz`（最低 0.2 秒）より
伸びた場合、`cmd_vel` 積分の側はその区間を積みません（1 秒前の指令を 1 回で積むと
1 秒ぶんの移動が一気に乗るため）。エンコーダ側にこの制限はありません。パルスの
差分は区間の長さによらず正確だからです。

## 手順

### 1. SD カードを作る

```bash
sudo python3 tools/image/create_image.py all --model pi5 --device /dev/sdX \
  --ssh-key ~/.ssh/id_ed25519.pub
```

`--model pi5` で `config.txt` に次が入ります。

```
dtparam=i2c_arm=on
dtparam=spi=on
dtparam=i2c_baudrate=62500
usb_max_current_enable=1
dtoverlay=pwm-2chan,pin=12,func=4,pin2=13,func2=4
```

`usb_max_current_enable=1` は Pi 5 のときだけ入ります。制御基板が 40 ピンヘッダから
5V を入れる構成では **USB-C の PD 交渉が起きない**ので、ファームウェアは供給能力を
知らないまま USB 全体を 600 mA に絞ります（LiDAR を挿すと足りません）。これは
「5V は十分に取れる」と宣言するだけで、**実際に流せるかは基板側の話**です。USB-C の
小さな電源で動かすときは外してください。

これに `provision.sh` が `dtoverlay=daifuku-pwm-clk` を足します（下記）。

`pwm-2chan` は bcm2835 向けのオーバレイですが、`bcm2712-rpi.dtsi` が
`pwm: &pwm0` → `pwm0: &rp1_pwm0` と付け替えているので Pi 5 でも RP1 の PWM に
当たります。`func=4` は `pwm-2chan-overlay.dts` 自身が挙げる正当な組み合わせ
（PWM0: 12,4(Alt0) / PWM1: 13,4(Alt0)）です。

**ただしノードが当たることと、PWM が出ることは別です。** このオーバレイは
クロックを設定しません（`/boot/firmware/overlays/README` の pwm-2chan に
「Currently the clock must have been enabled and configured by other means」と
あり、`clock` パラメータは informational）。Pi 4 ではファームウェアが PWM クロックを
立てるので露見しませんが、Pi 5 では RP1 のクロックを誰かが設定する必要があります。
**Ubuntu 24.04 の raspi カーネルでは `clk_pwm0` が親の決まらない孤児クロックのまま
レート 0 で、`rpi-pwm 1f00098000.pwm: failed to get clock rate` になり、`period` の
書き込みが EINVAL で弾かれます**（2026-08-04 実測。`6.8.0-1047` と `6.8.0-1060` の
両方で確認）。

そこで自前のオーバレイ `daifuku-pwm-clk` で親クロックを明示します
（[`tools/image/overlays/daifuku-pwm-clk.dts`](../../tools/image/overlays/daifuku-pwm-clk.dts)）。
`.dtbo` も `config.txt` の `dtoverlay=` 行も `provision.sh` が入れるので、**効き始めるのは
プロビジョニング後の再起動から**です（udev ルールと同じ）。`dtc` が開発ホストにあるとは
限らずコンパイルは機体でしかできないため、`create_image.py` は行を書きません（先に
書くと、初回起動のあいだだけ実体の無いオーバレイを指すことになる）。適用されていれば
`clk_pwm0` は `xosc` の子になり、レートは 50 MHz になります。

```bash
sudo grep clk_pwm0 /sys/kernel/debug/clk/clk_summary   # xosc の下でレート≠0 か
sudo cat /sys/kernel/debug/clk/clk_pwm0/clk_parent     # 空なら親が選ばれていない
sudo cat /sys/kernel/debug/clk/clk_pwm0/clk_possible_parents
```

素の状態では `clk_parent` が**空**で、候補は `pll_video_sec xosc clksrc_gp0..gp5`。
既定の選択は登録されていない `clksrc_gpN` のどれかなので孤児になります。`pll_video_sec`
も選べますが、こちらはレート 0 で、起こすと `vc4-kms-v3d` が使う `pll_video` 系に触る
ことになるので `xosc` にしてあります。同じ理由で `clk_audio_in` / `clk_audio_out` も
孤児のままです（音声を使うなら同じ手が要る）。

オーバレイを書き換えるときは、`config.txt` に足す前に合成結果を確認できます。
壊れた `.dtbo` を指定したまま再起動すると SSH で接続できなくなります。

```bash
dtmerge /boot/firmware/bcm2712-rpi-5-b.dtb /tmp/a.dtb \
  /boot/firmware/overlays/pwm-2chan.dtbo pin=12 func=4 pin2=13 func2=4
dtmerge /tmp/a.dtb /tmp/b.dtb /boot/firmware/overlays/daifuku-pwm-clk.dtbo
dtc -I dtb -O dts /tmp/b.dtb 2>/dev/null | grep -A16 'pwm@98000 {'
```

再起動せずに試すこともできます。`sudo dtoverlay daifuku-pwm-clk` で適用してから
`rpi-pwm` を bind し直すと、`of_clk_set_defaults()` が再実行されます。

```bash
sudo dtoverlay daifuku-pwm-clk
echo 1f00098000.pwm | sudo tee /sys/bus/platform/drivers/rpi-pwm/unbind
echo 1f00098000.pwm | sudo tee /sys/bus/platform/drivers/rpi-pwm/bind
```

ネット上でよく見る `dtoverlay=pwm-pi5` は**使えません**。`rpi-6.12.y` の
`overlays/Makefile` に無く（あるのは `pwm` / `pwm-2chan` / `pwm-gpio` /
`pwm-gpio-fan` / `pwm-ir-tx` / `pwm-pio` / `pwm1`）、書いても無視されます。

`provision.sh` は `tools/image/udev/99-daifuku-raspicat.rules` を
`/etc/udev/rules.d/` へ入れます。コンテナは `user: "1000:1000"` で走り、補助
グループを引き継がないので、`/sys/class/pwm` 配下と `/dev/gpiochip*` と
`/dev/i2c-1` の所有者を 1000:1000 にしています。**ルールが入るのは起動後なので、
`/sys/class/pwm` は再起動するまで root のままです**（udev はデバイスの add でしか
発火しない）。プロビジョニング後の再起動はグループ反映だけの話ではありません。

ロボット LAN にルータがなく、初回セットアップの通信を Wi-Fi に通す場合は
`--gateway none` と `--wifi-ssid` を指定します
（[`tools/image/README.md`](../../tools/image/README.md#2-カードを作る)）。

**Pi 5 は RTC のバックアップ電池が無いと過去の時刻で起動します**。NTP が効く前に
apt が走ると全リポジトリが `Release file ... is not valid yet` で拒否されるので、
NTP に接続し、[時刻が合ったことを確認](../usage/troubleshooting.md#raspberry-pi-と-pc-の時刻がずれる)
してから `sudo bash tools/image/provision.sh` をやり直してください。
初回セットアップ前で `systemd-timesyncd` を使っている場合は `sudo timedatectl set-ntp true` で自動同期を有効にします。

#### インターネットがない現場で RViz PC と時刻を合わせる

RViz PC（`192.168.1.1`）をロボット LAN の NTP サーバーにし、Pi（`192.168.1.50`）からの
UDP 123 を許可します。NixOS の運用例では、PC 側の Chrony で `allow 192.168.1.50/32` と
`local stratum 10` を設定します。上流 NTP がなくても Pi を PC の時計に合わせられますが、
PC 自体の時計が正確な UTC になるわけではありません。PC がいないときに Pi は公開 NTP へフォールバックしません。

- 新しくカードを作る場合は、`create_image.py all` または `configure` に
  `--ntp-server 192.168.1.1` を渡します。初回の apt や Docker の取得には別途インターネット接続が必要です。
- 既存の Pi へ反映する場合は、走行と録画を止め、`/etc/chrony/chrony.conf` を退避します。
  `/etc/daifuku/provision.env` に `DAIFUKU_NTP_SERVER=192.168.1.1` を設定し、新しい
  チェックアウトから `sudo bash tools/image/provision.sh` を実行します。この処理は
  時刻設定だけでなくホストのセットアップ全体を再実行します。新しい gPTP のサービス定義は
  その後の再起動で稼働中のプロセスに反映されます。

`chronyc sources -n` で `^* 192.168.1.1` を、`chronyc tracking` で `Leap status` が
`Normal` であることを確認します。Mid-360 側は [gPTP の確認](lidar.md#時刻同期)を行います。

### 2. 起動する

再起動後に `swapon --show` と `zramctl` を実行し、LZ4の `/dev/zram0`（2 GiB）と
`/dev/zram1`（3 GiB）が有効か確認します。既定ではディスク上のスワップファイルを
作りません。既存機のスワップはセットアップ時に停止・削除しません。

OS・Docker・航法ワークスペースはmicroSDに置き、外付けSSDは録画専用にします。
`/mnt/ssd` を設定する場合はそのSSDのUUIDを使い、`nofail,x-systemd.automount,x-systemd.device-timeout=5s`
を指定します。機体固有のUUIDはセットアップで書き込みません。

つくば2026を使う場合は、起動前に
`src/daifuku_maps/maps/tsukuba2026/` の `tsukuba2026_localization_020m.pgm` と
`tsukuba2026_navigation_roadway_side_only_015m.pgm` がGit LFSのポインタではなく実体であることを確認します。
取得できなかった場合は [セットアップ手順](../../tools/image/README.md#リポジトリの持ち込み方)
に従ってください。

```bash
# .env の COMPOSE_FILE が compose.common.yaml:compose.original.yaml を指していること（既定）
docker compose up -d
```

`compose.original.yaml` が raspicat サービスに `driver:=original` を渡し、`/sys/class/pwm` と
`/sys/devices` を rw で足します（カーネルの PWM サブシステムにキャラクタデバイスの
API が無いので sysfs を通すしかなく、Docker は既定で `/sys` を read-only で見せる
ため）。

この手順の Pi 5 は Ubuntu 24.04 を使うため、ROS 2 Humble と機体ノードはコンテナで実行します。

### EMCL3DをGPUで実行する

GPU利用時は`compose.vulkan.yaml`を最後に重ねます。通常構成はCPU専用のままです。
ホストはV3DカーネルドライバとDRM render/primary nodeが必要です。Pi 5のGPUは
[Mesa V3DV](https://docs.mesa3d.org/drivers/v3d.html)で使います。
GPUイメージには`shell.nix`で固定したMesaを同梱します。
ホストのMesaライブラリはコンテナへコピーしません。

ホストでGPUノードとそのGIDを確認し、リポジトリルートの`.env`へ設定します。
`renderD128`とは限らないので、実際のV3DノードのGIDを使ってください。
Mesaはprimary nodeも参照するため、`/dev/dri`全体と両ノードのグループ権限を渡します。
render nodeだけではGPUを使えても`MESA: error: Opening  failed`が出ます。

```bash
ls -l /dev/dri/
stat -c '%n %g' /dev/dri/renderD128 /dev/dri/card*
```

```dotenv
COMPOSE_FILE=docker/raspberrypi/compose.common.yaml:docker/raspberrypi/compose.original.yaml:docker/raspberrypi/compose.vulkan.yaml
RENDER_GID=renderノードのGID
VIDEO_GID=primaryノードのGID
EMCL3D_COMPUTE_BACKEND=vulkan
```

```bash
docker compose build workspace-build
docker compose up -d
docker compose exec ros2 vulkaninfo --summary
docker compose exec ros2 /ros_entrypoint.sh ros2 launch daifuku_bringup \
  navigation.19f.launch.py localization:=emcl3d
```

`vulkaninfo`でV3DのハードウェアGPUが表示されることを確認します。
llvmpipe/lavapipeはCPUによるソフトウェア実装なのでGPU利用の確認にはなりません。
GPUが無い場合やVulkan対応でビルドしていない場合、EMCL3Dはエラーを出し、
CPUには自動で切り替わりません。
GPU利用を含むPi 5実機での性能・走行は別途確認が必要です。

同じGPU対応バイナリでCPUへ切り替える場合は、起動時に明示します。

```bash
docker compose exec ros2 /ros_entrypoint.sh ros2 launch daifuku_bringup \
  navigation.19f.launch.py localization:=emcl3d emcl3d_compute_backend:=cpu
```

GPUへ戻す指定は`emcl3d_compute_backend:=vulkan`です。切替にはnavigationの再起動が必要です。
優先順位は起動引数、`EMCL3D_COMPUTE_BACKEND`、合成した
`localization/emcl3d.yaml`の`compute_backend`の順です。
GPU Composeでは環境変数の既定が`vulkan`、通常構成ではYAMLの`cpu`を使います。
Vulkanへの依存自体をなくす場合は`.env`からGPU Composeを外して通常イメージで
`docker compose up -d`を実行し、`workspace-build`でCPU専用に再ビルドします。

### 3. 確認する

```bash
ros2 lifecycle get /raspicat_driver              # active になっていること
ros2 topic hz /odom
ros2 service call /motor_power std_srvs/srv/SetBool '{data: true}'
ros2 topic pub --times 20 /cmd_vel_teleop geometry_msgs/msg/Twist \
  '{linear: {x: 0.05}, angular: {z: 0.0}}'
```

Mid-360の時刻同期は`systemctl is-active livox-phc2sys livox-ptp4l`で確認します
（[時刻同期](lidar.md#時刻同期)）。

配線していなくてもここまでは通ります。`/sys/class/pwm/pwmchip0/pwm0/{period,duty_cycle}`
を直接読めば、指令どおりの値が出ているかをオシロなしで確かめられます。

エンコーダが効いているかは、**モータ OFF のまま回転を指令して `odom` が動かない
こと**で見ます。ノードのログは「カウンタが読めた」ことまでしか保証しません。カウンタが
答えないあいだドライバは `cmd_vel` の積分に落ちるので、配線していなければこの確認は
必ず「動いてしまう」側に出ます（それが正しい答えです）。

`ros2` コマンドは `--once` や `--times` を付けて自分で終わらせてください。`Ctrl-C` や
`timeout` で落とすことを繰り返すと、グラフは正常に見えるのにそのノードだけデータが
届かなくなることがあります（[トラブルシューティング](../usage/troubleshooting.md#ros2コマンドを何度か中断したあとそのノードだけ届かなくなる)）。

## 実機での確認と較正

2026-08-04 に Pi 5 Model B Rev 1.1（8GB・Ubuntu 24.04.4・6.8.0-1060-raspi）に
Raspberry Pi Cat の HAT を載せ、**車輪を浮かせた状態でモータを回すところまで**
確かめました。これは初回の確認範囲で、その後の床上での較正は下に記載します。
ピン・チャネル・アドレス・デバイスパスは
パラメータに出してあるので、`src/daifuku_config/robot/robot/raspicat_driver.yaml` を直せばコードは
触らずに済みます。

速度指令の受信から PWM までは一致します。指令周波数は
`steps_per_revolution / (2π) × ω` で、`period` を読めばオシロなしで検算できます
（`linear.x = 0.1` なら 15707963 ns。これは `steps_per_revolution` が 400 だった
時点の実測値で、いまの 447 では 14056343 ns になります）。

**較正はこの段階で 1 度、車輪を浮かせて済ませました。** 右車輪だけを回して 11148
パルスぶん（9.972 回転）測り、`pulses_per_revolution = 1118`（エンコーダ）と
`steps_per_revolution = 570`（ステップ）を得ています。導出は
[`src/daifuku_config/README.md`](../../src/daifuku_config/README.md)。

**ただし浮かせて数えた値は床の上では合いませんでした。** 2026-08-08 に Mid-360 が
見る前方の壁を物差しに 0.10〜0.40 m/s で 20 脚測り、**1073 / 447** へ替えました
（指令より 27% 余計に走り、`odom` は実距離より 3〜8% 少なく出ていた）。
`pulses_per_revolution` は 1 つの値で全速度には合いません（不足が距離ではなく経過時間に
比例する。**原因は未解明で、カウンタの読み出しではない**）。詳細は
[`src/raspicat_driver/README.md`](../../src/raspicat_driver/README.md#較正2026-08-08-に床の上で測り直し)。
**この 2 つは浮かせたままでは詰められません** — 床に降ろして、エンコーダから独立した
物差し（壁か巻尺）で測ること。

機器の同定と権限については、次を確認済みです。いずれも失敗に気づきにくいため、
ノードを起動する前に確認してください。

| 項目 | 実測 |
| --- | --- |
| PWM のオーバレイ | `pwm-2chan.dtbo` は実在（`pwm-pi5.dtbo` は無い）。ただし**存在することと PWM が出ることは別**で、このオーバレイはクロックを設定しない。親クロックは `daifuku-pwm-clk` で名指しする |
| PWM のクロック | `clk_pwm0` が `xosc` の下に 50 MHz でぶら下がっていること。孤児（親が空・レート 0）だと `period` の書き込みが EINVAL |
| PWM の出どころ | `pwmchip0` → `.../1f00098000.pwm`（RP1・npwm=4）。`pwmchip_match` の `98000.pwm` は `find_pwmchip` が部分一致で拾う。`pwmchip1` は SoC 側の `107d517a80.pwm` |
| gpiochip | `/dev/gpiochip4` が `pinctrl-rp1`（54 本）。`gpiochip0`〜`3` は `gpio-brcmstb@...` |
| 所有者 | `provision.sh` を流した直後は `/sys/class/pwm` が root のまま。**再起動で `ubuntu:ubuntu` になる**。またチャネルの export は子デバイスの `add` ではなく `pwmchip` への `change` で飛ぶので、udev ルールは両方を見る必要がある |
| AppArmor | Docker 既定の `docker-default` は `/sys/fs` 以外の `/sys/**` への書き込みを拒否する。所有者が合っていても export が EACCES になり、監査ログにも残らない。`compose.original.yaml` の `security_opt: apparmor=unconfined` で外してある |
| I2C | パルスカウンタ 0x10 / 0x11 が応答する。62.5 kHz は RP1 の DesignWare コントローラでも効いていて、142 秒の連続読み出しで `pulses counters failed` は 0 件 |
| 片輪駆動 | 右だけを回すあいだ左のカウンタは**厳密に 0**（`period` も初期値のまま）。チャネルと方向線が左右で独立していることの確認になる |

初回の確認では、次の項目が残りました。別の機体や荷重で使う場合も確認してください。

| 項目 | 見かた | 直す場所 |
| --- | --- | --- |
| 方向の極性 | 前進を指令して両輪が同じ向きに回るか。**確かめたのは右輪の 1 方向だけ** | `direction_*_forward_level` |
| 荷重下の実速度 | 0.1 m/s を 10 秒指令して巻尺と `/odom` を比べる。較正済みなので一致するはずで、ずれるならすべりか較正 | `steps_per_revolution` |
| **電源** | 制御基板は 40 ピンヘッダ経由で Pi に 5V を供給する。Pi 5 の電流で足りるか。無負荷では `vcgencmd get_throttled` が `0x0` | — |
| 基板の閉ループの余裕 | 速度の閉ループは制御基板の中にある。**無荷重は 2026-08-08 に済み**（0.10〜0.40 m/s で実速度の落ちなし）。残っているのは**荷重をかけた側**で、荷重をかけても巻尺が指令に追いつくか。落ちるなら基板のループが飽和している | — |

## 関連

- [`src/daifuku_config/README.md`](../../src/daifuku_config/README.md) — 設定値の由来
- [`tools/image/README.md`](../../tools/image/README.md) — SD カードの作成
- [`docker/raspberrypi/README.md`](../../docker/raspberrypi/README.md) — コンテナ構成
- [Raspberry Pi 4 で動かす](raspberry-pi-4.md) — Pi 4 での差分と、公式実装（rtmouse）を選ぶ場合
