# GUI付き開発コンテナ

ルートの`shell.nix`と同じROS 2 Humble環境をDockerで使います。
ロボット用EthernetはDHCPを使用せず、
`192.168.1.0/24`の固定IPで構成します。

## 構成

- ROS 2 Humbleと、ワークスペースのビルド・実行に必要な依存
- `daifuku_autonomous.repos`で取得するRaspberry Pi Catのパッケージ
- Livox SDK2、Rust・colconのツールチェーン
- RVizなどのGUI（Linux X11、WSLg、またはWindows X Server）
- ROS 2通信用のhost network

Raspberry Pi本体のOS、GPIOカーネルドライバ、モータードライバはコンテナ化しません。
それらは実機Raspberry Piへ導入し、PC側コンテナとはEthernet上のROS 2で通信します。

## tools/の構成

`tools/windows/`のスクリプトはWindowsホスト（PowerShell、Podman Hyper-V）で、
`tools/linux/`のスクリプトはLinux/WSLホスト（bash）で実行します。
`tools/build-workspace.sh`だけはコンテナ内で動くビルドスクリプトで、イメージに
`build-autonomous`として組み込まれます。

| スクリプト | 用途 | 管理者権限 |
|---|---|---|
| `windows/up.ps1` / `linux/up.sh` | 固定IP設定、X Server起動、Compose起動までの一括実行 | あり（内部で昇格） |
| `windows/shell.ps1` / `linux/shell.sh` | 起動済みコンテナへ入る | なし |
| `windows/network.ps1` / `linux/network.sh` | ホストの固定IPだけを設定・解除 | あり |
| `windows/rviz.ps1` | コンテナ内のRVizをWindows画面へ表示 | なし |
| `windows/rqt.ps1` | コンテナ内のrqt（既定は`daifuku_rqt`の操作パネル）をWindows画面へ表示 | なし |
| `windows/pi-ros.ps1` | SSH経由で実機の`ros2`コマンドを実行 | なし |
| `windows/podman-network.ps1` | Podman VMを実機Ethernetへ接続（初回のみ） | あり |
| `windows/common.ps1` | 上記が読み込む共通処理（単体では実行しない） | — |

WSLから`tools/linux/up.sh`を実行した場合のみ、Windows側の固定IP設定のために
`tools/windows/network.ps1`を管理者権限で呼び出します。

`raspberrypi/`と共通の部分は[`docker/common/`](../../docker/common)にあります。イメージには
`docker/common/entrypoint.sh`が`/ros_entrypoint.sh`として入り、`tools/linux/`は
`docker/common/lib/compose.sh`を読み込みます。

## 固定IP

| 機器 | アドレス |
|---|---|
| Windows / Linuxホスト（このセグメントのゲートウェイ） | `192.168.1.1/24` |
| Podman Hyper-V VM | `192.168.1.2/24` |
| WSL2（bridged。下の「Docker Desktop / WSL2」） | `192.168.1.3/24` |
| Raspberry Pi Cat | `192.168.1.50/24` |
| Livox Mid-360 | `192.168.1.108/24` |

Raspberry Pi Catにつながる専用Ethernet NICを確認してください。起動処理はそのNICの
既存ネットワーク設定を切り替えます。社内LANなどにつながったNICを選択しないでください。

### Raspberry Pi側

Piの`/etc/netplan/99-livox.yaml`を次の内容にします。複数のNetplanファイルはマージされる
ため、cloud-init側に`dhcp4: true`があっても、優先度の高いこのファイルで明示的に
`false`へ上書きします。

```yaml
network:
  version: 2
  renderer: networkd
  ethernets:
    eth0:
      dhcp4: false
      addresses:
        - 192.168.1.50/24
      optional: true
```

```bash
sudo chmod 600 /etc/netplan/99-livox.yaml
sudo netplan generate
sudo netplan apply
ip -brief address show eth0
```

Wi-Fiをインターネット用のデフォルト経路、有線をPi/Livox専用ネットワークとして使用します。

## Linux（Ubuntu）

ホストにDocker Engine、Docker Compose v2、NetworkManagerが必要です。

```bash
sudo apt install network-manager
export RASPICAT_ETHERNET_IF=enp3s0  # NICが1個だけなら省略可
bash docker/dev/tools/linux/up.sh
```

`linux/up.sh`は次の順序で処理します。

1. `raspicat-docker-dev`というNetworkManagerプロファイルを作成
2. ホストを`192.168.1.1/24`に設定（DHCP/NATなし）
3. Dockerイメージをビルドしてコンテナを起動

```bash
ssh ubuntu@192.168.1.50
```

終了後にネットワーク設定も戻す場合は、次を実行します。

```bash
bash docker/dev/tools/linux/network.sh down "$RASPICAT_ETHERNET_IF"
```

## Windows + Podman Hyper-V

Windows PowerShellから起動します。`windows/up.ps1`はPodman Hyper-V APIを明示的に使用し、
固定IP設定とVcXsrv Display `:400`の起動後にComposeを実行します。

```powershell
# アダプター名は Get-NetAdapter で確認
.\docker\dev\tools\windows\up.ps1
# 自動判定できない場合
.\docker\dev\tools\windows\up.ps1 -EthernetAlias "vEthernet (RasPiCat External)"
```

管理者権限の確認画面が開き、ICS/DHCP共有を解除してWindows側へ
`192.168.1.1/24`を設定します。旧環境の`OpenDHCPServer`サービスが存在する場合は、
ファイルを削除せずサービスを停止・無効化します。Piは常に`192.168.1.50`です。

実機はWindows側から直接確認できます。

```powershell
ping 192.168.1.50
ssh ubuntu@192.168.1.50
```

固定IPを解除する場合は管理者PowerShellで実行します。

```powershell
.\docker\dev\tools\windows\network.ps1 -Mode Disable `
  -EthernetAlias "vEthernet (RasPiCat External)"
```

`windows/network.ps1 -Mode Static`は競合防止のため既存のICS共有を解除します。

### Docker Desktop / WSL2

Docker Desktopでhost networkingを有効にしてください。WSL2から使う場合は、Windows
11 22H2以降のmirrored networkingも推奨します。次は`%UserProfile%\.wslconfig`の設定例です。

```ini
[wsl2]
networkingMode=mirrored
firewall=true
```

設定変更後は`wsl --shutdown`を実行し、Docker Desktopを再起動します。mirroredは
ホストによっては失敗し、NATではなく`None`（NICが1枚も無い状態）にフォールバック
します。`wslinfo --networking-mode`で確認し、失敗する場合は
[ROS 2ネットワーク](network.md#wsl2から直接つなぐ)のbridgedを
使ってください。

WSL2シェルから起動する場合は、次を実行します。

```bash
bash docker/dev/tools/linux/up.sh
```

同じ制約はROS 2 DDSのマルチキャスト探索にも影響します。Docker Desktopのhost
networkingはLinux VM内のL4接続であり、コンテナからWindowsの物理NICへ直接bind
できません。実機のトピックが見えない場合、ライブDDSデバッグには次のいずれかを
使用してください。

- ネイティブUbuntu + Docker Engineで`network_mode: host`を使う
- mirrored networkingのWSL2内へDocker Engineを直接導入し、コンテナから実機側NICが
  見えることを確認して使う
- Piでrosbagを記録し、Docker Desktop側のこの環境で再生してローカルデバッグする

Windows + Docker Desktopでも、ビルド、GDB、RViz、rosbag再生には利用できます。

## コンテナの利用

```bash
bash docker/dev/tools/linux/shell.sh
# PowerShellの場合
.\docker\dev\tools\windows\shell.ps1
```

コンテナ内では`build-autonomous`で開発用ワークスペースをビルドします。
変更ごとの反映手順は[日常操作](../usage/operations.md#設定変更を反映する)を参照してください。

```bash
build-autonomous
source install/local_setup.bash
ros2 pkg list | grep raspicat
ros2 pkg prefix daifuku_bringup
ros2 topic list
```

ワークスペース全体はコンテナの`/workspaces/daifuku_autonomous`へマウントされます。
Raspberry Pi Catのパッケージもこのワークスペースでビルドします。
`build`、`install`、`log`はホストのリポジトリ直下に保存されます。
依存を追加するときは`shell.nix`を編集し、イメージを作り直してください。

既定では実機と同じ`ROS_DOMAIN_ID=90`とFast DDSのUDPv4通信を使います。
実機との通信は次のコマンドで確認できます。

```bash
ros2 topic echo --once /odom
ros2 run tf2_ros tf2_echo odom base_footprint
ros2 topic hz /scan
```

Podman Hyper-V VMを実機と同じEthernetへ直接接続すると、Windows画面のRVizから実機の
DDSトピックをライブ表示できます。管理者PowerShellで一度だけ次を実行してください。
既存のPodman NAT用`vsock0`は残したまま、外部NIC `raspi0`へ
`192.168.1.2/24`を設定します。

```powershell
.\docker\dev\tools\windows\podman-network.ps1
```

`compose.yaml`は`network_mode: host`なので、コンテナを起動し直せばPiと同一セグメントで
DDSマルチキャストを使用します。

```powershell
$env:DOCKER_HOST = "npipe:////./pipe/podman-hyperv"
Remove-Item Env:DOCKER_CONTEXT -ErrorAction SilentlyContinue
docker compose -f docker/dev/compose.yaml up -d
# VcXsrvの起動も含めてRVizをバックグラウンド起動
.\docker\dev\tools\windows\rviz.ps1

# 設定変更後などにRVizを再起動
.\docker\dev\tools\windows\rviz.ps1 -Restart
```

操作パネル（[`daifuku_rqt`](../../src/daifuku_rqt/README.md)）も同じ形で起動します。
新規パッケージなので、初回は`build-autonomous`でビルドしてから実行してください。

```powershell
.\docker\dev\tools\windows\rqt.ps1
.\docker\dev\tools\windows\rqt.ps1 -Restart

# rqtはプラグイン一覧をキャッシュするので、建てたのに出てこないときに使う
.\docker\dev\tools\windows\rqt.ps1 -ForceDiscover -Restart

# 素のrqtを開いて Plugins > Raspicat から足す（他のプラグインと並べたいとき）
.\docker\dev\tools\windows\rqt.ps1 -NoStandalone
```

`-Plugin`の値はプラグインIDとクラス名に部分一致するかで照合します。大文字と小文字は区別せず、
既定のパッケージ名`daifuku_rqt`でプラグインが一意に決まります。一致しないときはrqtが
起動せずに終了します。理由は`/tmp/rqt.log`、候補はコンテナ内の`rqt --list-plugins`で確認できます。

起動ログは次のコマンドで確認できます。

```powershell
podman exec daifuku-raspicat-dev tail -n 50 /tmp/rviz.log
podman exec daifuku-raspicat-dev tail -n 50 /tmp/rqt.log
```

SSH経由で実機の状態だけを確認するときは、PowerShellスクリプトも使用できます。
Windows側でDDSを起動せず、固定IP`192.168.1.50`へSSHして`ros2`を実行します。

```powershell
# トピック一覧
.\docker\dev\tools\windows\pi-ros.ps1

# ノード一覧、詳細、1メッセージ、周波数
.\docker\dev\tools\windows\pi-ros.ps1 -Action Nodes
.\docker\dev\tools\windows\pi-ros.ps1 -Action Info -Topic /odom
.\docker\dev\tools\windows\pi-ros.ps1 -Action Echo -Topic /odom
.\docker\dev\tools\windows\pi-ros.ps1 -Action Hz -Topic /scan

# 実機が別アドレスの場合
.\docker\dev\tools\windows\pi-ros.ps1 -PiAddress 192.168.1.60

# ドメインIDやログインユーザーを変える場合
.\docker\dev\tools\windows\pi-ros.ps1 -DomainId 10 -User ubuntu
```

固定アドレスへ直接SSHするため、Windows側でのDDS探索は行いません。BatchModeで接続
するので、公開鍵によるSSHログインを設定しておいてください。

次は自律移動をRViz付きで起動する例です。

```bash
ros2 launch daifuku_bringup navigation.19f.launch.py \
  use_rviz:=true
```

`use_rviz`の既定は`false`なので、RVizを表示するこの例では明示します。この起動確認だけでは
モーター電源を有効にしません。

**navigationのlaunchはセンサーのドライバを起動しません。** ドライバの引数（`lidar_z`、
`publish_lidar_tf`、`mid360_config`）は機体側の`robot.launch.py`にあります。実機では
ドライバが`raspicat`サービスとして常駐します。navigation / mappingが起動するのは、
点群を`/scan`に変換する処理（`daifuku_perception`の`scan_pipeline.launch.py`）だけです。
この環境で変換だけを試すなら、次のコマンドでも起動できます。

```bash
ros2 launch daifuku_perception scan_pipeline.launch.py
```

`/scan_raw`が来ないときはまず`/livox/lidar`が届いているか見てください。この環境は
PC側なので、Mid-360を接続しておらず、バッグも再生していないときは空で正常です。

`/livox/lidar`は来ているのに`/scan_raw`だけが無いなら、スタンプ打ち直しを疑います。
中継は他のノードと同じ`Node`（`lib/daifuku_perception/restamp_scan.py`）です。実行ファイルが
無ければlaunchごとエラーで止まるので、`build-autonomous`を一度も通していない場合や
古い`install/`ボリュームが残っている場合でも、エラーを出さずに`/scan_raw`だけが欠けることは
ありません。まず`ros2 launch`のログを見てください。

```bash
ls $(ros2 pkg prefix daifuku_perception)/lib/daifuku_perception/
```

詳細は[LiDARとオドメトリ](lidar.md#タイムスタンプの打ち直し)と
[トラブルシューティング](../usage/troubleshooting.md#mid-360のスキャンが古すぎると拒否される)に
あります。

ネイティブノードをGDBで起動する場合は、例えば次のようにします。

```bash
gdb --args install/emcl2/lib/emcl2/emcl2_node \
  --ros-args --params-file src/daifuku_config/localization/emcl2.yaml
```

次はキーボードで操作する例です。

```bash
ros2 launch raspicat_bringup teleop.launch.py teleop:=key
```

手動指令の宛先は`/cmd_vel_teleop`です。上流のteleopがどこへ出すかは未確認なので、
使用前にトピックを確認してください。手動指令が優先され、最後の手動指令から
0.5秒で自律側に切り替わります。手動操作を終えた後に自律走行を再開させないには、ゴールを取り消します
（[日常操作](../usage/operations.md#controlshで操作する)）。

GUIが表示されない場合の確認項目です。

- WSLg: WSLシェルの`DISPLAY`と`WAYLAND_DISPLAY`が設定されているか確認
- Windows X Server: `windows/up.ps1`はVcXsrv Display `:400`を使用し、
  `DISPLAY=host.docker.internal:400.0`を設定
- Linux X11: 起動前に`xhost +si:localuser:root`、終了後に
  `xhost -si:localuser:root`を実行

## 手動でDockerだけ起動する場合

固定IPを別途設定済みなら、Composeを直接使用できます。

```bash
docker compose -f docker/dev/compose.yaml up -d --build
```

LinuxではGUIソケット用のオーバーライドも指定します。

```bash
docker compose -f docker/dev/compose.yaml -f docker/dev/compose.linux.yaml up -d --build
```

ただし、この方法では固定IP設定は実行されません。通常は`linux/up.sh`または`windows/up.ps1`を使って
ください。
